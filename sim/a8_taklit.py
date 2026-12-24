#!/usr/bin/env python3
"""SIYI A8 mini taklidi: UDP 37260'ta fotoğraf komutu (SDK 0x0C), HTTP 8082'de TF kart arayüzü, görüntü Gazebo'dan.

Aracın GERÇEK konumunu SITL'in SIM_STATE mesajından alır; tespit programı ise yalnızca EKF konumunu bilir.
"""
import argparse, functools, json, math, os, shutil, socket, subprocess, sys, threading, time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse
import cv2, numpy as np
K = Path(__file__).resolve().parent
sys.path.insert(0, str(K.parent))
import saha as s


def crc16(b):
    c = 0
    for x in b:
        c ^= x << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def paket(cmd, veri, seq=0):
    b = b"\x55\x66\x02" + len(veri).to_bytes(2, "little") + seq.to_bytes(2, "little") + bytes([cmd]) + veri
    return b + crc16(b).to_bytes(2, "little")


class Sahne:
    """Gazebo'yu duraklatılmış tutar; her fotoğrafta kamerayı yerine koyup birkaç adım ilerletir."""
    def __init__(self, gui=False):
        from gz.transport13 import Node
        from gz.msgs10.image_pb2 import Image
        os.environ["GZ_PARTITION"] = os.environ.get("GZ_PARTITION", "suas")
        ort = {**os.environ, "__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
               "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"}
        self.p = subprocess.Popen(["gz", "sim", "-s", "--headless-rendering", str(K / "veri/dunya.sdf")], env=ort,
                                  stdout=open(K / "veri/gz.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
        if gui:
            subprocess.Popen(["gz", "sim", "-g"], start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.n, self.kare, self.c = Node(), None, threading.Condition()
        self.n.subscribe(Image, "/a8/ham", self._al)
        son = time.time() + 60
        while time.time() < son:
            try:
                if self.cek(300, 50, 60, 0) is not None:
                    return
            except TimeoutError:
                pass
        raise TimeoutError("Gazebo kamerası görüntü vermedi (sim/veri/gz.log)")

    def _al(self, m):
        with self.c:
            self.kare = (m.header.stamp.sec + m.header.stamp.nsec / 1e9, m)
            self.c.notify_all()

    def _servis(self, ad, istek):
        from gz.msgs10.boolean_pb2 import Boolean
        ok, c = self.n.request(f"/world/suas/{ad}", istek, type(istek), Boolean, 2000)
        if not ok:
            raise TimeoutError(ad)

    def cek(self, x, y, z, yaw_ned, egim=(0.0, 0.0)):
        """yaw_ned: görüntünün üst kenarının pusula yönü (rad). egim: sağa/öne sapma (rad)."""
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.world_control_pb2 import WorldControl
        h = math.pi / 2 - yaw_ned                       # ENU yönü
        ust = np.array([math.cos(h), math.sin(h), 0]); sag = np.array([math.sin(h), -math.cos(h), 0])
        ileri = np.array([0, 0, -1.0]) + math.tan(egim[0]) * sag + math.tan(egim[1]) * ust
        ileri /= np.linalg.norm(ileri)
        sol = np.cross(ust, ileri); sol /= np.linalg.norm(sol)
        R = np.c_[ileri, sol, np.cross(ileri, sol)]     # gz kamera ekseni: x ileri, y sol, z yukarı
        B = np.zeros((4, 4))                            # dönüşten kuaterniyon: her yönde kararlı (özvektör yöntemi)
        B[0, 0] = np.trace(R); B[1:, 1:] = R + R.T - np.trace(R) * np.eye(3)
        B[0, 1:] = B[1:, 0] = R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]
        q = np.linalg.eigh(B)[1][:, -1]
        p = Pose(name="kamera"); p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = q
        self._servis("set_pose", p)
        with self.c:
            t0 = self.kare[0] if self.kare else -1
        self._servis("control", WorldControl(pause=True, multi_step=4))
        with self.c:                                    # yerleştirmeden sonraki en son kareyi bekle
            if not self.c.wait_for(lambda: self.kare and self.kare[0] > t0 + .05, 10):
                raise TimeoutError("kare")
            m = self.kare[1]
        return cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR)

    def kapat(self):
        import signal
        os.killpg(self.p.pid, signal.SIGINT)
        try:
            self.p.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(self.p.pid, signal.SIGKILL)


def http(kok, port):
    class H(SimpleHTTPRequestHandler):
        def log_message(self, *a): pass

        def do_GET(self):
            u = urlparse(self.path)
            if "/cgi-bin/media.cgi/api/v1/" not in u.path:
                return super().do_GET()
            q, v = {a: b[0] for a, b in parse_qs(u.query).items()}, {"media_type": 0}
            yol = q.get("path", "")
            dos = sorted((kok / yol).glob("*.jpg")) if yol else sorted(kok.glob("photo/*/*.jpg"))
            son = u.path.rsplit("/", 1)[1]
            if son == "getdirectories":
                v["directories"] = [{"name": d.name, "path": f"photo/{d.name}"} for d in sorted((kok / "photo").iterdir())]
            elif son == "getmediacount":
                v |= {"count": len(dos), "path": yol}
            else:
                b = int(q.get("start", 0)); dos = dos[b:b + int(q.get("count", 50))]
                v |= {"path": yol, "list": [{"name": d.name, "url": f"http://127.0.0.1:{port}/{d.relative_to(kok)}"} for d in dos]}
            g = json.dumps({"code": 200, "success": True, "data": v}).encode()
            self.send_response(200); self.send_header("Content-Length", str(len(g))); self.end_headers(); self.wfile.write(g)
    srv = ThreadingHTTPServer(("127.0.0.1", port), functools.partial(H, directory=str(kok)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--mav", type=int, default=14700, help="SITL SIM_STATE'in geldiği UDP portu")
    a.add_argument("--cikti", default=str(K / "veri/tfkart"))
    a.add_argument("--gimbal-hata", type=float, default=0.5, help="tam aşağıdan sapma, derece (1 sigma)")
    a.add_argument("--gui", action="store_true")
    a = a.parse_args()
    from pymavlink import mavutil
    kok = Path(a.cikti); shutil.rmtree(kok / "photo", ignore_errors=True)
    gun = kok / "photo" / time.strftime("%Y%m%d"); gun.mkdir(parents=True)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))      # betikten kapatılınca Gazebo da kapansın
    sahne, r = Sahne(a.gui), np.random.default_rng(7)
    http(kok, 8082)
    durum, kayit = {}, open(kok / "gercek_poz.csv", "w")
    kayit.write("dosya,x,y,z,yaw,egim_sag,egim_on\n")

    def dinle():
        m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{a.mav}", source_system=1, source_component=100)
        m.recv_match(type="HEARTBEAT", blocking=True)
        t = 0
        while True:
            if time.time() - t > 2:
                m.mav.command_long_send(1, 1, 511, 0, 108, 20000, 0, 0, 0, 0, 0); t = time.time()
            x = m.recv_match(type="SIM_STATE", blocking=True, timeout=1)
            if x:
                durum["s"] = (*s.xy(x.lat_int / 1e7, x.lon_int / 1e7), x.alt - s.EV_KOT, x.yaw)
    threading.Thread(target=dinle, daemon=True).start()
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); u.bind(("127.0.0.1", 37260))
    print("A8 taklidi hazır", flush=True)
    n = 0
    try:
        while True:
            b, kim = u.recvfrom(256)
            if b[:2] != b"\x55\x66" or crc16(b[:-2]) != int.from_bytes(b[-2:], "little") or b[7] != 0x0C or b[8] != 0:
                continue
            if "s" not in durum:
                u.sendto(paket(0x0B, b"\x01"), kim); continue
            x, y, z, yaw = durum["s"]
            e = np.radians(r.normal(0, a.gimbal_hata, 2))
            g = sahne.cek(float(x), float(y), z, yaw, e)
            g = cv2.GaussianBlur(g, (0, 0), .7)             # lens yumuşaklığı + algılayıcı gürültüsü
            g = cv2.add(g, cv2.resize(r.normal(0, 4, (1080, 1920, 3)).astype(np.float32), (3840, 2160), interpolation=cv2.INTER_NEAREST), dtype=cv2.CV_8U)
            n += 1
            ad = gun / f"IMG_{n:04d}.jpg"
            cv2.imwrite(str(ad) + ".tmp.jpg", g, [cv2.IMWRITE_JPEG_QUALITY, 90]); os.rename(str(ad) + ".tmp.jpg", ad)
            kayit.write(f"{ad.name},{x:.3f},{y:.3f},{z:.3f},{yaw:.4f},{e[0]:.5f},{e[1]:.5f}\n"); kayit.flush()
            u.sendto(paket(0x0B, b"\x00"), kim)
    finally:
        sahne.kapat()


if __name__ == "__main__":
    main()
