# SUAS 2027 görev simülasyonu

Skyway Range (Tulsa) pistinde tam otonom görev: kalkış, 5 tur, arama alanının taranması, uçuş sırasında insan ve valiz tespiti, kalkış noktasına iniş. Tamamı bilgisayarda, ArduCopter SITL ile gerçek zamanlı uçar.

[![Görev videosu](belgeler/gorev.jpg)](video/tanitim.mp4)

**[Tanıtım videosu](video/tanitim.mp4)** (5 dk, turlar 17 kat hızlandırılmış)

## Durum
- [x] Otonom uçuş
- [x] Kamera, insan ve valiz tespiti
- [x] Görevin ekran kaydı
- [ ] Haritalama
- [ ] İlk yardım kitinin bırakılması
- [ ] Helikopter iniş alanının seçilmesi

## Sonuç (5 tur, 24 Aralık 2026)
| | |
|---|---|
| Uçuş | 25,7 dk, 18,3 km, iniş hatası 5 cm |
| Batarya | %99 → %27 |
| Yerden yükseklik | 160-281 ft, arama alanının %100'ü tarandı |
| İnsan | 0,13 m hata, 8 fotoğraf, giysi renkleri doğru |
| Valiz | 0,21 m hata, 9 fotoğraf, rengi doğru |
| Yanlış insan adayı | 0 |
| Fotoğraf başına işlem | 656 ms (RTX 4050) |

Bunlar simülasyon sonuçlarıdır: hedefler tek bir yerleşimdedir, kameranın görüntüsü yapaydır. Gerçek uçuşta ve Jetson üzerinde henüz denenmedi.

| İnsan | Valiz |
|---|---|
| ![İnsan](belgeler/kanit_insan.jpg) | ![Valiz](belgeler/kanit_valiz.jpg) |

## Araç
6389 g (batarya ve 1,3 kg kit dahil), 13 m/s; güç modeli eCalc'e göre ayarlandı. Tattu 6S 33 Ah, Pixhawk Cube Orange, Jetson Orin NX 16 GB, SIYI A8 mini. Turlar 70 m, tarama araziden 50 m yükseklikte.

## Neyi nerede kullandım
| İş | Araç | Dosya |
|---|---|---|
| Uçuş denetimi | ArduCopter SITL | `suas.parm`, `arac_ecalc_seyir.parm` |
| Saha, rota ve uçuş öncesi denetim | Python, Shapely, USGS arazi verisi | `saha.py`, `rota.py`, `arazi.py` |
| Görevi yükleme ve uçurma | pymavlink | `ucus.py` |
| Bağlantı kopunca güvenlik | ArduPilot Lua | `baglanti.lua` |
| Yer istasyonu | QGroundControl 5.1.5 | `sim/qgc_akici.lua` (yalnızca simülasyon) |
| 3B saha ve 4K kamera | Gazebo Harmonic, NAIP hava fotoğrafı | `sim/dunya_uret.py` |
| SIYI A8 mini taklidi (UDP + HTTP) | Python, OpenCV | `sim/a8_taklit.py` |
| **Araçta çalışacak tespit programı** | **C++17**, YOLO26m, ONNX Runtime CUDA, OpenCV, MAVLink | `gozcu/gozcu.cpp` |
| Modelleri ONNX/FP16'ya çevirme | Ultralytics, PyTorch (yalnızca PC) | `gozcu/model_cevir.py` |
| Takip kamerası ve tespit penceresi | Gazebo, OpenCV | `sim/izle_dunya.py`, `sim/izle.py`, `sim/tespit_pencere.py` |
| Ekran kaydı ve kısa video | GStreamer, NVENC, Xlib | `kayit/` |
| Bağımsız doğrulama | `.BIN` uçuş kaydı | `dogrula.py`, `degerlendir.py` |

Tespit akışı: otopilottan konum → arama alanında 1,2 sn'de bir fotoğraf komutu → HTTP ile indirme → iki YOLO26 modeli → piksel konumunu arazi üzerinde GPS'e çevirme → aynı hedefin fotoğraflarını birleştirme → `sonuc.json`. Program hedeflerin gerçek yerini bilmez; karşılaştırmayı uçuştan sonra `degerlendir.py` yapar.

## Kurulum
Ubuntu 24.04, NVIDIA ekran kartı. Betikler şu yerleri bekler: `~/ardupilot` (denenen sürüm `5b556d3ffd`, `./waf configure --board sitl && ./waf copter`), `~/ardupilot_gazebo`, `~/Applications/QGroundControl*.AppImage` ve Gazebo Python paketlerini gören `~/venv-ardupilot`.

```bash
~/venv-ardupilot/bin/pip install pymavlink numpy shapely matplotlib opencv-python pillow
sudo apt install libopencv-dev libcurl4-openssl-dev cmake unzip
./kurulum.sh                                                    # ONNX Runtime, modeller, Gazebo modelleri
python3 -m venv .venv-model
.venv-model/bin/pip install ultralytics==8.4.254 safetensors onnx onnxslim onnxconverter-common python-xlib nvidia-cudnn-cu13 nvidia-cublas nvidia-cuda-runtime nvidia-cufft
.venv-model/bin/python gozcu/model_cevir.py
cmake -S gozcu -B gozcu/build && cmake --build gozcu/build      # Jetson'da: -DORT=/onnxruntime/yolu
~/venv-ardupilot/bin/python sim/dunya_uret.py --manken 355 -40 --yon 245 --ust sarı --alt mavi --valiz mor
```

## Çalıştırma
```bash
./baslat.sh                              # yalnızca uçuş, QGroundControl ile
TUR=1 ./tespit_ucusu.sh kisa             # 1 tur + tarama + tespit (~10 dk)
./tespit_ucusu.sh tam --qgc              # 5 turluk tam görev
./kayit/kayit.sh kayit                   # tam görev + ekran kaydı
~/venv-ardupilot/bin/python ucus.py --hiz 25 --ad hizli && ~/venv-ardupilot/bin/python dogrula.py hizli    # ekransız, hızlı
```
- Çıktılar `cikti/AD/` altındadır. Ekran kaydı yan yana iki 1920x1080 ekran ister ve **ikisini de baştan sona kaydeder**.
- Ortam değişkenleri: `TUR` (5), `TUR_ALT` (70 m), `TARAMA_HIZ` (13 m/s), `SERIT_ARASI` (25 m).
- 1 turlu ölçümde taramanın enerjisi: 13 m/s 59,9 Wh, 10 m/s 70,1 Wh, 8 m/s 82,3 Wh. Yavaşlamak pil kazandırmıyor.
- Kayıttan yeniden işleme: `gozcu/calistir.sh gozcu/ayar.json CIKTI --tekrar pozlar.csv FOTO_KLASORU`

## Güvenlik davranışı
Uçuş sınırı veya 400 ft aşımı: RTL. Batarya %20: RTL, %10: LAND. Yer istasyonu bağlantısı 15 sn yok: RTL, 90 sn yok: motorlar kapanır. Denemek için `ucus.py --ariza baglanti` veya `--ariza batarya`.

## Varsayımlar
- Saha koordinatları ve irtifa sınırları **2026** el kitabından; 2027 el kitabı çıkınca `saha.py` güncellenmeli.
- Tur noktaları örnektir. Resmi turlar yarışmada verilir, `rota.py` içindeki `NOKTALAR` değişir.
- Güç modeli eCalc tahminidir; gerçek uçuş verisiyle düzeltilmeli. Videodaki drone modeli temsilidir.

## Kaynaklar
- [SUAS 2027 Primer](https://suas-competition.org/s/SUAS_2027_Primer_and_Task_Ideas.pdf), [2026 el kitabı](https://robonation.gitbook.io/suas-resources/2026-team-handbook)
- Modeller (depoda yok): [visdrone-yolo26m](https://huggingface.co/dronefreak/visdrone-yolo26m) ve [Ultralytics YOLO26](https://docs.ultralytics.com/models/yolo26/), AGPL-3.0
- Gazebo Fuel, OpenRobotics (depoda yok): Rescue Randy (CC BY 4.0), Suitcase1, Suitcase2
- Hava fotoğrafı USGS NAIP, arazi USGS 10 m DEM; `gozcu/ucuncu`: [nlohmann/json](https://github.com/nlohmann/json) (MIT), MAVLink C başlıkları
