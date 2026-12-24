// gozcu: araçta çalışan tespit programı (Jetson / PC aynı kod).
// Arama alanına girince SIYI A8 mini'ye 4K fotoğraf çektirir, fotoğrafı Ethernet'ten indirir, KÜÇÜLTMEDEN karolar
// halinde YOLO'dan geçirir, insanı ve yanındaki valizi GPS koordinatına çevirip sonuc.json'a yazar.
//   gozcu ayar.json cikti_klasoru [--tekrar pozlar.csv foto_klasoru]
#include <arpa/inet.h>
#include <curl/curl.h>
#include <onnxruntime_cxx_api.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <thread>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "json.hpp"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

using json = nlohmann::json;
using saat = std::chrono::steady_clock;
namespace fs = std::filesystem;
static std::atomic<bool> dur{false};
static double simdi() { return std::chrono::duration<double>(saat::now().time_since_epoch()).count(); }

// ---------------------------------------------------------------- saha: koordinat ve arazi
struct Saha {
    double ev_lat, ev_lon, C, hfov, aralik;
    std::vector<cv::Point2f> alan;
    double la0, la1, lo0, lo1; int n; std::vector<double> z;
    static constexpr double K = 111320.0;
    explicit Saha(const json& a) {
        ev_lat = a["ev"][0]; ev_lon = a["ev"][1]; C = std::cos(ev_lat * M_PI / 180);
        hfov = a["yatay_gorus_derece"].get<double>() * M_PI / 180; aralik = a["foto_araligi_sn"];
        for (auto& p : a["alan"]) { auto q = xy(p[0], p[1]); alan.emplace_back(q.x, q.y); }
        auto& d = a["arazi"]; la0 = d["lat"][0]; la1 = d["lat"][1]; lo0 = d["lon"][0]; lo1 = d["lon"][1]; n = d["n"];
        z = d["z"].get<std::vector<double>>();
    }
    cv::Point2d xy(double lat, double lon) const { return {(lon - ev_lon) * K * C, (lat - ev_lat) * K}; }  // doğu, kuzey (m)
    std::pair<double, double> ll(cv::Point2d p) const { return {ev_lat + p.y / K, ev_lon + p.x / (K * C)}; }
    double kot(cv::Point2d p) const {                                      // arazi kotu, m MSL (çift doğrusal)
        auto [lat, lon] = ll(p);
        double i = std::clamp((lat - la0) / (la1 - la0) * (n - 1), 0.0, n - 1.001), j = std::clamp((lon - lo0) / (lo1 - lo0) * (n - 1), 0.0, n - 1.001);
        int a = i, b = j; double u = i - a, v = j - b;
        auto Z = [&](int r, int c) { return z[r * n + c]; };
        return Z(a, b) * (1 - u) * (1 - v) + Z(a + 1, b) * u * (1 - v) + Z(a, b + 1) * (1 - u) * v + Z(a + 1, b + 1) * u * v;
    }
    double uzaklik(cv::Point2d p) const { return cv::pointPolygonTest(alan, cv::Point2f(p.x, p.y), true); }  // içeride +
};

struct Poz { double t = 0, x = 0, y = 0, z = 0, yon = 0; };                 // z: m MSL, yon: pusula (rad)

// Kamera tam aşağı bakar (gimbal), görüntünün üstü aracın burnudur.
struct Izdusum {
    const Saha& s; Poz p; double f; cv::Size b;
    Izdusum(const Saha& s, Poz p, cv::Size b) : s(s), p(p), f(b.width / 2.0 / std::tan(s.hfov / 2)), b(b) {}
    cv::Point2d yere(cv::Point2d px) const {
        double sag = (px.x - b.width / 2.0) / f, on = (b.height / 2.0 - px.y) / f, h = p.z - s.kot({p.x, p.y});
        cv::Point2d q;
        for (int i = 0; i < 4; i++) {
            q = {p.x + h * (sag * std::cos(p.yon) + on * std::sin(p.yon)), p.y + h * (-sag * std::sin(p.yon) + on * std::cos(p.yon))};
            h = p.z - s.kot(q);
        }
        return q;
    }
    cv::Point2d piksele(cv::Point2d q) const {
        double h = p.z - s.kot(q), dx = (q.x - p.x) / h, dy = (q.y - p.y) / h;
        return {b.width / 2.0 + f * (dx * std::cos(p.yon) - dy * std::sin(p.yon)), b.height / 2.0 - f * (dx * std::sin(p.yon) + dy * std::cos(p.yon))};
    }
};

// ---------------------------------------------------------------- MAVLink: uçuş kontrolcüsünden konum
class Mav {
    int fd; sockaddr_in kars{}; bool var = false; std::thread th; std::mutex m; std::deque<Poz> poz; const Saha& s; uint8_t hedef = 1;
    void yolla(const mavlink_message_t& x) {
        uint8_t b[MAVLINK_MAX_PACKET_LEN]; int n = mavlink_msg_to_send_buffer(b, &x);
        sendto(fd, b, n, 0, reinterpret_cast<sockaddr*>(&kars), sizeof kars);
    }
    void dongu() {
        double son = 0; uint8_t b[2048]; mavlink_message_t x; mavlink_status_t st;
        while (!dur) {
            sockaddr_in kim{}; socklen_t l = sizeof kim;
            ssize_t n = recvfrom(fd, b, sizeof b, 0, reinterpret_cast<sockaddr*>(&kim), &l);
            if (n > 0) { kars = kim; var = true; }
            for (ssize_t i = 0; i < n; i++) if (mavlink_parse_char(MAVLINK_COMM_0, b[i], &x, &st)) al(x);
            if (var && simdi() - son > 1) {
                son = simdi(); mavlink_message_t y;
                mavlink_msg_heartbeat_pack(hedef, MAV_COMP_ID_ONBOARD_COMPUTER, &y, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
                yolla(y);
                mavlink_msg_command_long_pack(hedef, MAV_COMP_ID_ONBOARD_COMPUTER, &y, hedef, 1, MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                              MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 40000, 0, 0, 0, 0, 0);
                yolla(y);
            }
        }
    }
    void al(const mavlink_message_t& x) {
        if (x.compid != MAV_COMP_ID_AUTOPILOT1) return;
        if (x.msgid == MAVLINK_MSG_ID_HEARTBEAT) { hedef = x.sysid; havada = mavlink_msg_heartbeat_get_base_mode(&x) & MAV_MODE_FLAG_SAFETY_ARMED; }
        if (x.msgid != MAVLINK_MSG_ID_GLOBAL_POSITION_INT) return;
        mavlink_global_position_int_t g; mavlink_msg_global_position_int_decode(&x, &g);
        auto q = s.xy(g.lat / 1e7, g.lon / 1e7);
        std::lock_guard k(m);
        poz.push_back({simdi(), q.x, q.y, g.alt / 1000.0, g.hdg / 100.0 * M_PI / 180});
        if (poz.size() > 250) poz.pop_front();
    }
public:
    std::atomic<bool> havada{false};
    Mav(const Saha& s, int port) : s(s) {
        fd = socket(AF_INET, SOCK_DGRAM, 0); timeval tv{0, 200000}; setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port);
        if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a)) throw std::runtime_error("MAVLink portu açılamadı: " + std::to_string(port));
        th = std::thread([this] { dongu(); });
    }
    ~Mav() { dur = true; th.join(); close(fd); }
    std::optional<Poz> son() { std::lock_guard k(m); if (poz.empty() || simdi() - poz.back().t > 1) return {}; return poz.back(); }
    std::optional<Poz> an(double t) {                                       // t anındaki poz; sonraki örnek gelene kadar bekler
        for (int d = 0; d < 50; d++) {
            { std::lock_guard k(m);
              for (size_t i = 1; i < poz.size(); i++) if (poz[i].t >= t && poz[i - 1].t <= t) {
                  auto &a = poz[i - 1], &b = poz[i]; double u = (t - a.t) / std::max(1e-6, b.t - a.t);
                  return Poz{t, a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.z + u * (b.z - a.z), a.yon + u * std::remainder(b.yon - a.yon, 2 * M_PI)};
              } }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return {};
    }
};

// ---------------------------------------------------------------- SIYI A8 mini: UDP komut + HTTP indirme
class Siyi {
    int fd; std::string kok; uint16_t sira = 0; CURL* c;
    static uint16_t crc(const std::vector<uint8_t>& b, size_t n) {
        uint16_t r = 0;
        for (size_t i = 0; i < n; i++) { r ^= b[i] << 8; for (int k = 0; k < 8; k++) r = r & 0x8000 ? (r << 1) ^ 0x1021 : r << 1; }
        return r;
    }
    static size_t yaz(char* p, size_t a, size_t b, void* v) { auto& d = *static_cast<std::vector<uchar>*>(v); d.insert(d.end(), p, p + a * b); return a * b; }
    std::vector<uchar> get(const std::string& u) {
        std::vector<uchar> d; curl_easy_setopt(c, CURLOPT_URL, u.c_str()); curl_easy_setopt(c, CURLOPT_WRITEDATA, &d);
        long kod = 0; if (curl_easy_perform(c) != CURLE_OK) return {};
        curl_easy_getinfo(c, CURLINFO_RESPONSE_CODE, &kod); if (kod != 200) d.clear();
        return d;
    }
    json api(const std::string& u) { auto d = get(kok + "//cgi-bin/media.cgi/api/v1/" + u); auto j = json::parse(d, nullptr, false); return j.is_object() ? j.value("data", json::object()) : json::object(); }
public:
    Siyi(const std::string& ip, int http) : kok("http://" + ip + ":" + std::to_string(http)), c(curl_easy_init()) {
        curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, yaz); curl_easy_setopt(c, CURLOPT_TIMEOUT, 5L); curl_easy_setopt(c, CURLOPT_NOSIGNAL, 1L);
        fd = socket(AF_INET, SOCK_DGRAM, 0); timeval tv{1, 0}; setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(37260); inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
        if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a)) throw std::runtime_error("kamera adresi");
    }
    ~Siyi() { close(fd); curl_easy_cleanup(c); }
    bool cek() {                                                            // 0x0C fotoğraf; 0x0B geri bildirimini bekler
        uint8_t cop[256]; while (recv(fd, cop, sizeof cop, MSG_DONTWAIT) > 0) {}
        std::vector<uint8_t> b{0x55, 0x66, 1, 1, 0, uint8_t(sira & 255), uint8_t(sira >> 8), 0x0C, 0}; sira++;
        uint16_t k = crc(b, b.size()); b.push_back(k & 255); b.push_back(k >> 8);
        if (send(fd, b.data(), b.size(), 0) < 0) return false;
        for (;;) { ssize_t n = recv(fd, cop, sizeof cop, 0); if (n < 0) return false; if (n >= 9 && cop[7] == 0x0B) return cop[8] == 0; }
    }
    int sayi() { return api("getmediacount?media_type=0&path=").value("count", -1); }
    cv::Mat indir(int no, const fs::path& yol) {                                                 // karttaki no'lu (0'dan) fotoğraf
        for (int d = 0; d < 20 && !dur; d++) {
            auto j = api("getmedialist?media_type=0&path=&start=" + std::to_string(no) + "&count=1");
            if (j.contains("list") && !j["list"].empty()) {
                auto g = get(j["list"][0]["url"]); if (!g.empty()) { auto m = cv::imdecode(g, cv::IMREAD_COLOR); if (!m.empty()) { std::ofstream(yol, std::ios::binary).write(reinterpret_cast<char*>(g.data()), g.size()); return m; } }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        return {};
    }
};

// ---------------------------------------------------------------- YOLO26 (NMS'siz): çıktı [1,300,6]
struct Kutu { cv::Rect2f r; float g; int sinif; };
class Yolo {
    Ort::Session o{nullptr}; std::string gir, cik;
public:
    static constexpr int B = 1280;
    Yolo(Ort::Env& e, const std::string& yol) {
        Ort::SessionOptions so; so.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
        const char* h = std::getenv("GOZCU_HIZLANDIRICI"); std::string hz = h ? h : "cuda";
        if (hz == "tensorrt") { OrtTensorRTProviderOptions t{}; t.trt_fp16_enable = 1; t.trt_max_partition_iterations = 10; t.trt_min_subgraph_size = 5; so.AppendExecutionProvider_TensorRT(t); }
        if (hz != "cpu") { OrtCUDAProviderOptions q{}; so.AppendExecutionProvider_CUDA(q); }
        o = Ort::Session(e, yol.c_str(), so);
        Ort::AllocatorWithDefaultOptions a; gir = o.GetInputNameAllocated(0, a).get(); cik = o.GetOutputNameAllocated(0, a).get();
    }
    std::vector<Kutu> bul(const cv::Mat& k, float esik) {                   // k: tam 1280x1280 BGR
        cv::Mat b = k.isContinuous() ? k : k.clone();                       // renk/biçim dönüşümü modelin içinde, GPU'da
        std::array<int64_t, 4> d{1, B, B, 3}; auto bel = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        auto t = Ort::Value::CreateTensor<uint8_t>(bel, b.data, b.total() * 3, d.data(), 4);
        const char *g[] = {gir.c_str()}, *c[] = {cik.c_str()};
        auto y = o.Run(Ort::RunOptions{}, g, &t, 1, c, 1); auto s = y[0].GetTensorTypeAndShapeInfo().GetShape();
        if (s.size() != 3 || s[2] != 6) throw std::runtime_error("beklenmeyen model çıktısı");
        const float* p = y[0].GetTensorData<float>(); std::vector<Kutu> r;
        for (int i = 0; i < s[1]; i++, p += 6) if (p[4] >= esik) r.push_back({{p[0], p[1], p[2] - p[0], p[3] - p[1]}, p[4], int(p[5])});
        return r;
    }
};

// ---------------------------------------------------------------- aynı nesnenin farklı fotoğraflardaki tespitlerini birleştirme
// Modeli görüntünün çeyrek tur döndürülmüş halleriyle de çalıştırır: yatan insanı her açıda tanımıyor.
static std::vector<Kutu> bul_donuk(Yolo& y, const cv::Mat& k, float esik, std::initializer_list<int> turlar) {
    std::vector<Kutu> r; const float B = Yolo::B;
    for (int d : turlar) {
        cv::Mat c; if (!d) c = k; else cv::rotate(k, c, d == 1 ? cv::ROTATE_90_CLOCKWISE : d == 2 ? cv::ROTATE_180 : cv::ROTATE_90_COUNTERCLOCKWISE);
        for (auto q : y.bul(c, esik)) {
            auto a = q.r;
            if (d == 1) q.r = {a.y, B - a.x - a.width, a.height, a.width};
            if (d == 2) q.r = {B - a.x - a.width, B - a.y - a.height, a.width, a.height};
            if (d == 3) q.r = {B - a.y - a.height, a.x, a.height, a.width};
            r.push_back(q);
        }
    }
    std::sort(r.begin(), r.end(), [](auto& a, auto& b) { return a.g > b.g; });
    return r;
}

struct Kume { cv::Point2d p; double w = 0, en = 0; std::set<int> foto; int sinif = 0; };
struct Kumeler {
    double yaricap; std::vector<Kume> k{};
    Kume& ekle(cv::Point2d p, double g, int foto, int sinif) {
        Kume* e = nullptr; double u = yaricap;
        for (auto& a : k) if (double d = cv::norm(a.p - p); d < u) { u = d; e = &a; }
        if (!e) { k.push_back({p, 0, 0, {}, sinif}); e = &k.back(); }
        e->p = (e->p * e->w + p * g) * (1 / (e->w + g)); e->w += g; e->foto.insert(foto);
        if (g > e->en) { e->en = g; e->sinif = sinif; }
        return *e;
    }
    const Kume* en_iyi() const { const Kume* e = nullptr; for (auto& a : k) if (a.foto.size() >= 2 && (!e || a.w > e->w)) e = &a; return e; }
};

// ---------------------------------------------------------------- renkler: her fotoğraf güveniyle oy verir
using Oy = std::map<std::string, double>;
static std::string renk_adi(cv::Vec3b bgr, int beyaz = 165) {
    cv::Mat h; cv::cvtColor(cv::Mat(1, 1, CV_8UC3, cv::Scalar(bgr[0], bgr[1], bgr[2])), h, cv::COLOR_BGR2HSV);
    int H = h.at<cv::Vec3b>(0)[0], S = h.at<cv::Vec3b>(0)[1], V = h.at<cv::Vec3b>(0)[2];
    if (V < 45) return "siyah";
    if (S < 50) return V > beyaz ? "beyaz" : "gri";
    if (H < 9 || H >= 170) return "kırmızı";
    if (H < 21) return V < 140 ? "kahverengi" : "turuncu";
    return H < 34 ? "sarı" : H < 86 ? "yeşil" : H < 131 ? "mavi" : H < 156 ? "mor" : "pembe";
}
static cv::Vec3b ortanca(const std::vector<cv::Vec3b>& p) {
    cv::Vec3b r; for (int c = 0; c < 3; c++) { std::vector<uchar> v; for (auto& a : p) v.push_back(a[c]); std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); r[c] = v[v.size() / 2]; }
    return r;
}
// Zeminden ayrılan pikselleri bulur, gövdenin uzun ekseni boyunca ikiye böler. Geniş yarı (omuz+kol) üst giysidir.
static void insan_renk(const cv::Mat& g, cv::Rect2f k, double guven, double m_px, Oy& ust, Oy& alt) {
    cv::Rect r = cv::Rect(k) & cv::Rect(0, 0, g.cols, g.rows), dis = cv::Rect(r.x - 15, r.y - 15, r.width + 30, r.height + 30) & cv::Rect(0, 0, g.cols, g.rows);
    if (r.area() < 200 || r.area() < .97 * k.area()) return;                // insan fotoğrafın kenarında kesik olabilir: yalnızca pantolon görünüp gömlek sanılıyordu
    cv::Mat lab; cv::cvtColor(g(dis), lab, cv::COLOR_BGR2Lab); cv::Rect ic = r - dis.tl(); std::vector<cv::Vec3b> z, zb;
    for (int y = 0; y < lab.rows; y++) for (int x = 0; x < lab.cols; x++) if (!ic.contains({x, y})) { z.push_back(lab.at<cv::Vec3b>(y, x)); zb.push_back(g.at<cv::Vec3b>(y + dis.y, x + dis.x)); }
    if (z.empty()) return;
    cv::Vec3b m = ortanca(z); cv::Vec3b mb = ortanca(zb); int beyaz = std::clamp(int(1.35 * std::max({mb[0], mb[1], mb[2]})), 100, 200);     // ölçülen: beyaz kumaş zeminin 1,55-1,84 katı parlak, gri ~0,95 katı
    cv::Mat mk(r.size(), CV_8U, cv::Scalar(0)), kap, et, ist, mrk;
    for (int y = 0; y < r.height; y++) for (int x = 0; x < r.width; x++) {
        auto p = lab.at<cv::Vec3b>(y + ic.y, x + ic.x);                     // gölge yalnızca koyulaşır, renk değişmez
        if (std::hypot(p[1] - m[1], p[2] - m[2]) > 14 || p[0] - m[0] > 50) mk.at<uchar>(y, x) = 255;
    }
    cv::morphologyEx(mk, kap, cv::MORPH_CLOSE, cv::Mat::ones(5, 5, CV_8U));
    int s = cv::connectedComponentsWithStats(kap, et, ist, mrk), en = 0;          // en büyük parça insandır
    for (int i = 1; i < s; i++) if (!en || ist.at<int>(i, cv::CC_STAT_AREA) > ist.at<int>(en, cv::CC_STAT_AREA)) en = i;
    std::vector<cv::Point2f> n; std::vector<cv::Vec3b> c;
    for (int y = 0; y < r.height; y++) for (int x = 0; x < r.width; x++) if (en && et.at<int>(y, x) == en && mk.at<uchar>(y, x)) { n.emplace_back(x, y); c.push_back(g.at<cv::Vec3b>(y + r.y, x + r.x)); }
    if (n.size() < 60) return;
    cv::Mat v(int(n.size()), 2, CV_32F, n.data()); cv::PCA pca(v, cv::Mat(), cv::PCA::DATA_AS_ROW, 1);
    std::vector<float> t; for (auto& p : n) t.push_back((p.x - pca.mean.at<float>(0)) * pca.eigenvectors.at<float>(0, 0) + (p.y - pca.mean.at<float>(1)) * pca.eigenvectors.at<float>(0, 1));
    auto [a, b] = std::minmax_element(t.begin(), t.end()); float t0 = *a, L = *b - *a;
    if (L * m_px < 1.2) { ust[renk_adi(ortanca(c), beyaz)] += .05 * guven; return; }        // ayakta ya da oturuyor: üstten pantolon görünmez, uydurma
    std::vector<cv::Vec3b> y[2];
    for (size_t i = 0; i < t.size(); i++) { float u = (t[i] - t0) / L; if (u > .2 && u < .42) y[0].push_back(c[i]); if (u > .58 && u < .8) y[1].push_back(c[i]); }
    if (y[0].size() < 15 || y[1].size() < 15) return;
    int us = y[0].size() >= y[1].size() ? 0 : 1; double n0 = y[us].size(), n1 = y[1 - us].size();
    guven *= std::max(.02, (n0 - n1) / (n0 + n1));                          // yarılar eşit genişlikteyse hangisinin gömlek olduğu belirsiz: oyu az sayılır
    if (std::getenv("GOZCU_RENK")) std::cerr << "RENK " << renk_adi(ortanca(y[us]), beyaz) << ' ' << n0 << ' ' << renk_adi(ortanca(y[1 - us]), beyaz) << ' ' << n1 << '\n';
    ust[renk_adi(ortanca(y[us]), beyaz)] += guven; alt[renk_adi(ortanca(y[1 - us]), beyaz)] += guven;
}
static json cogunluk(const Oy& o) {
    if (o.empty()) return nullptr;
    double t = 0; auto e = o.begin(); for (auto i = o.begin(); i != o.end(); ++i) { t += i->second; if (i->second > e->second) e = i; }
    return json{{"renk", e->first}, {"oy_orani", e->second / t}};
}

class Isleyici {
    const Saha& s; fs::path d; Ort::Env env{ORT_LOGGING_LEVEL_ERROR, "gozcu"}; Yolo insan, genel; std::ofstream csv; double en_i = 0, en_v = 0; struct Renk { cv::Point2d p; Oy ust, alt; }; std::vector<Renk> giysi; Oy valiz_oy;
    std::vector<double> sure;
    // Hazır model tepeden bakışta valizi buluyor ama adını şaşırıyor (çoğunlukla "uçurtma"). Bu yüzden ada değil,
    // insana yakınlığa ve gerçek boyuta bakılır. Kendi modelimizde "valiz" sınıfı olunca bu kural gereksizleşir.
    static bool valiz_mi(const Kutu& k, double m_px) {
        double u = std::max(k.r.width, k.r.height) * m_px, n = std::min(k.r.width, k.r.height) * m_px;
        return k.sinif != 0 && u > .35 && u < 1.3 && n > .2;
    }
    static cv::Mat kes(const cv::Mat& g, cv::Point2d m, int b) {
        cv::Rect r(std::clamp(int(m.x) - b / 2, 0, g.cols - b), std::clamp(int(m.y) - b / 2, 0, g.rows - b), b, b); return g(r);
    }
    void kanit(const cv::Mat& g, cv::Rect2f r, const std::string& ad) {
        int b = 400; int x = std::clamp(int(r.x + r.width / 2) - b / 2, 0, g.cols - b), y = std::clamp(int(r.y + r.height / 2) - b / 2, 0, g.rows - b);
        cv::Mat k = g(cv::Rect(x, y, b, b)).clone(); cv::rectangle(k, r - cv::Point2f(x, y), {0, 255, 255}, 1);
        cv::resize(k, k, {}, 2, 2, cv::INTER_CUBIC); cv::imwrite((d / ad).string(), k);
    }
public:
    Kumeler insanlar{4, {}}, valizler{2.5, {}};
    Isleyici(const Saha& s, const fs::path& kok, fs::path d) : s(s), d(d), insan(env, (kok / "model/insan_visdrone26m.onnx").string()),
        genel(env, (kok / "model/genel_coco26m.onnx").string()), csv(d / "tespitler.csv") {
        cv::Mat bos(Yolo::B, Yolo::B, CV_8UC3, cv::Scalar::all(114)); insan.bul(bos, .5); genel.bul(bos, .5);   // ısınma
        csv << "foto,tur,sinif,guven,dogu,kuzey,px,py,pw,ph\n";
    }
    struct Foto { int no; fs::path yol; Poz p; };
    std::vector<Foto> eskiler; cv::Point2d bakilan{1e9, 1e9};
    bool gorunur(const Foto& f, cv::Size b, cv::Point2d m) { auto q = Izdusum(s, f.p, b).piksele(m); return cv::Rect(0, 0, b.width, b.height).contains(cv::Point(q.x, q.y)); }
    // İnsanın çevresini 640 pikselden 2 kat büyütüp dört yönde inceler: giysi rengi ve valiz.
    void yakindan(int no, const cv::Mat& g, const Poz& p, cv::Point2d m) {
        constexpr int B = Yolo::B; Izdusum iz(s, p, g.size()); cv::Mat b; cv::Size tum; cv::Point of;
        cv::Mat c = kes(g, iz.piksele(m), B / 2); c.locateROI(tum, of); cv::resize(c, b, {B, B}, 0, 0, cv::INTER_CUBIC);
        auto geri = [&](Kutu k) { k.r = cv::Rect2f(k.r.x / 2 + of.x, k.r.y / 2 + of.y, k.r.width / 2, k.r.height / 2); return k; };
        for (auto k : bul_donuk(insan, b, .15f, {0, 1, 2, 3})) if (k.sinif <= 1) {
            k = geri(k); auto q = iz.yere(orta(k.r)); if (cv::norm(q - m) > 1.2) continue;    // daha uzaktaki kutu valiz olabilir
            insanlar.ekle(q, k.g, no, k.sinif); kaydet("insan_yakin", no, k, q);
            break;                                                              // fotoğraf başına en güçlü kutu
        }
        // Giysi rengi modelin kutusuna bağlı değil: kutu bazen gövdenin yalnızca yarısını kapsıyor
        { float y = 1.2f * iz.f / (p.z - s.kot(m)); auto o = iz.piksele(m); giysi.push_back({m, {}, {}}); insan_renk(g, cv::Rect2f(o.x - y, o.y - y, 2 * y, 2 * y), 1, 1.2 / y, giysi.back().ust, giysi.back().alt); }
        for (auto k : bul_donuk(genel, b, .25f, {0, 1})) {
            k = geri(k); auto q = iz.yere(orta(k.r)); double u = cv::norm(q - m);
            if (!valiz_mi(k, (p.z - s.kot(q)) / iz.f) || u < 1.2 || u > 8) continue;    // mankenin kendisi / uzaktaki nesne
            valizler.ekle(q, k.g, no, k.sinif); kaydet("valiz", no, k, q);
            cv::Rect o = cv::Rect(k.r.x + k.r.width * .3f, k.r.y + k.r.height * .3f, std::max(3.f, k.r.width * .4f), std::max(3.f, k.r.height * .4f)) & cv::Rect(0, 0, g.cols, g.rows);
            std::vector<cv::Vec3b> r; for (int y = o.y; y < o.br().y; y++) for (int x = o.x; x < o.br().x; x++) r.push_back(g.at<cv::Vec3b>(y, x));
            if (!r.empty()) valiz_oy[renk_adi(ortanca(r))] += k.g;
            if (k.g > en_v) { en_v = k.g; kanit(g, k.r, "kanit_valiz.jpg"); }
            break;
        }
    }
    static cv::Point2d orta(const cv::Rect2f& r) { return {r.x + r.width / 2, r.y + r.height / 2}; }
    void kaydet(const char* tur, int no, const Kutu& k, cv::Point2d q) {
        csv << no << ',' << tur << ',' << k.sinif << ',' << k.g << ',' << q.x << ',' << q.y << ',' << k.r.x << ',' << k.r.y << ',' << k.r.width << ',' << k.r.height << std::endl;
    }
    void isle(int no, const cv::Mat& g, const Poz& p, const fs::path& yol) {
        double t0 = simdi(); constexpr int B = Yolo::B; Izdusum iz(s, p, g.size());
        auto bas = [](int boy) { int n = std::max(1, int(std::ceil((boy - 160.) / (B - 160)))); std::vector<int> r;   // en az 160 px bindirme
                                 for (int i = 0; i < n; i++) r.push_back(n == 1 ? 0 : int(std::lround(double(i) * (boy - B) / (n - 1)))); return r; };
        std::vector<Kutu> ks;
        for (int y : bas(g.rows)) for (int x : bas(g.cols))
            for (auto& k : bul_donuk(insan, g(cv::Rect(x, y, B, B)), .25f, {0, 1})) if (k.sinif <= 1) { k.r += cv::Point2f(x, y); ks.push_back(k); }
        std::sort(ks.begin(), ks.end(), [](auto& a, auto& b) { return a.g > b.g; });
        std::vector<cv::Point2d> alinan;
        for (auto& k : ks) {
            auto q = iz.yere(orta(k.r)); if (s.uzaklik(q) < -5) continue;                     // arama alanı dışı
            if (std::any_of(alinan.begin(), alinan.end(), [&](auto& a) { return cv::norm(a - q) < 1.5; })) continue;   // karo bindirmesi
            alinan.push_back(q); insanlar.ekle(q, k.g, no, k.sinif); kaydet("insan", no, k, q);
            if (k.g > en_i) { en_i = k.g; kanit(g, k.r, "kanit_insan.jpg"); }
        }
        eskiler.push_back({no, yol, p});
        if (auto* e = insanlar.en_iyi()) {
            cv::Point2d m = e->p;
            if (cv::norm(m - bakilan) > 3) {                                    // yeni en olası insan: önceki fotoğraflara dön
                bakilan = m; valizler.k.clear(); valiz_oy.clear(); en_v = 0;
                for (auto& f : eskiler) if (f.no != no && gorunur(f, g.size(), m)) if (auto h = cv::imread(f.yol.string()); !h.empty()) yakindan(f.no, h, f.p, m);
            }
            if (gorunur(eskiler.back(), g.size(), m)) yakindan(no, g, p, m);
        }
        sure.push_back(simdi() - t0);
        std::printf("foto %d: %zu insan adayı, %.0f ms\n", no, alinan.size(), sure.back() * 1000); std::fflush(stdout);
        sonuc();
    }
    void sonuc() {
        auto yap = [&](const Kume& k) { auto [a, o] = s.ll(k.p); return json{{"lat", a}, {"lon", o}, {"foto_sayisi", k.foto.size()}, {"en_yuksek_guven", k.en}, {"toplam_guven", k.w}, {"sinif", k.sinif}}; };
        json j{{"insan", nullptr}, {"valiz", nullptr}, {"insan_adaylari", json::array()}, {"islenen_foto", sure.size()}};
        if (auto* e = insanlar.en_iyi()) {
            j["insan"] = yap(*e); Oy u, a;
            for (auto& r : giysi) if (cv::norm(r.p - e->p) < insanlar.yaricap) { for (auto& [n, w] : r.ust) u[n] += w; for (auto& [n, w] : r.alt) a[n] += w; }
            j["insan"]["ust_giysi"] = cogunluk(u); j["insan"]["alt_giysi"] = cogunluk(a);
        }
        if (auto* e = valizler.en_iyi()) { j["valiz"] = yap(*e); j["valiz"]["renk"] = cogunluk(valiz_oy); }
        for (auto& k : insanlar.k) j["insan_adaylari"].push_back(yap(k));
        auto u = sure; std::sort(u.begin(), u.end());
        if (!u.empty()) j["foto_basina_ms"] = {{"ortanca", u[u.size() / 2] * 1000}, {"en_cok", u.back() * 1000}};
        std::ofstream(d / "sonuc.tmp") << j.dump(1); fs::rename(d / "sonuc.tmp", d / "sonuc.json");
    }
};

int main(int n, char** v) try {
    if (n < 3) { std::cerr << "kullanım: gozcu ayar.json cikti [--tekrar pozlar.csv foto_klasoru]\n"; return 2; }
    std::signal(SIGINT, [](int) { dur = true; }); std::signal(SIGTERM, [](int) { dur = true; });
    curl_global_init(CURL_GLOBAL_DEFAULT);
    json a = json::parse(std::ifstream(v[1])); Saha s(a); fs::path d = v[2]; fs::create_directories(d / "foto");
    Isleyici is(s, fs::absolute(v[1]).parent_path(), d);
    if (n == 6 && std::string(v[3]) == "--tekrar") {                          // kayıtlı uçuşu yeniden işle
        std::ifstream f(v[4]); std::string l; std::getline(f, l);
        while (std::getline(f, l) && !dur) {
            for (auto& c : l) if (c == ',') c = ' ';
            std::istringstream q(l); int no; std::string ad; Poz p; q >> no >> ad >> p.x >> p.y >> p.z >> p.yon;
            fs::path yol = fs::path(v[5]) / ad; auto g = cv::imread(yol.string()); if (g.empty()) { std::cerr << "okunamadı: " << ad << "\n"; continue; }
            is.isle(no, g, p, yol);
        }
        return 0;
    }
    Mav mav(s, a.value("mavlink_port", 14690)); std::string ip = a.value("kamera_ip", "127.0.0.1"); int http = a.value("kamera_http", 8082);
    Siyi kom(ip, http), ind(ip, http);
    int taban = kom.sayi(); if (taban < 0) throw std::runtime_error("kameranın fotoğraf arayüzüne ulaşılamadı");
    std::mutex m; std::condition_variable cv_; std::deque<std::pair<int, Poz>> is_kuyruk; bool bitti = false; size_t en_kuyruk = 0;
    std::ofstream pz(d / "pozlar.csv"); pz.precision(10); pz << "foto,dosya,dogu,kuzey,kot,yon\n";
    std::thread isci([&] {
        for (;;) {
            std::unique_lock k(m); cv_.wait(k, [&] { return bitti || !is_kuyruk.empty(); });
            if (is_kuyruk.empty()) return;
            auto [no, p] = is_kuyruk.front(); is_kuyruk.pop_front(); k.unlock();
            fs::path yol = d / "foto" / cv::format("%04d.jpg", no); auto g = ind.indir(taban + no - 1, yol);
            if (g.empty()) { std::cerr << "foto " << no << " indirilemedi\n"; continue; }
            try { is.isle(no, g, p, yol); } catch (const std::exception& e) { std::cerr << "işleme hatası: " << e.what() << "\n"; }
        }
    });
    std::cout << "gozcu hazır; arama alanı bekleniyor" << std::endl;
    int no = 0, kacan = 0; bool uctu = false; double sonraki = 0;
    while (!dur) {
        auto p = mav.son(); uctu |= mav.havada;
        if (uctu && !mav.havada) break;                                       // indi
        if (p && p->z - s.kot({p->x, p->y}) > 30 && s.uzaklik({p->x, p->y}) > -20 && simdi() >= sonraki) {
            double t = simdi(); sonraki = std::max(sonraki + s.aralik, t + s.aralik * .5);
            if (kom.cek()) {
                no++; auto q = mav.an(t);
                if (q) { pz << no << ",IMG_" << cv::format("%04d", taban + no) << ".jpg," << q->x << ',' << q->y << ',' << q->z << ',' << q->yon << std::endl;
                         std::lock_guard k(m); is_kuyruk.emplace_back(no, *q); en_kuyruk = std::max(en_kuyruk, is_kuyruk.size()); cv_.notify_one(); }
                else std::cerr << "foto " << no << " için konum yok\n";
            } else { kacan++; std::cerr << "fotoğraf komutu yanıtsız\n"; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    { std::lock_guard k(m); bitti = true; } cv_.notify_one(); isci.join();
    std::cout << "bitti: " << no << " fotoğraf, " << kacan << " kaçan, kuyruk en çok " << en_kuyruk << std::endl;
    return 0;
} catch (const std::exception& e) { std::cerr << "HATA: " << e.what() << "\n"; return 1; }
