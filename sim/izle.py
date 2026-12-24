#!/usr/bin/env python3
"""Gazebo'da canlı izleme (yalnızca görüntü). Aracın gerçek konumu SITL'den ayrı bir MAVLink hattıyla gelir (UDP 14710).

Dünya duraklatılmış durur; saniyede 30 kez drone ile takip kamerası TEK komutta birlikte yerleştirilip bir adım ilerletilir.
Böylece drone görüntüde titremez, kareler eşit zaman aralığındadır. Gazebo'nun kendi takip kamerası ikisini ayrı ayrı
güncellediği için 13 m/s'de drone kareden kareye 10-70 piksel sıçrıyordu.
"""
import bisect, collections, math, os, signal, subprocess, sys, threading, time
from pathlib import Path
import numpy as np
K = Path(__file__).resolve().parent
sys.path.insert(0, str(K.parent))
os.environ["GZ_PARTITION"] = "izle"
import saha as s
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
FPS, GECIKME = 30, .15                      # görüntü 0,15 sn geriden gelir: her kare iki gerçek konum arasında hesaplanır
ARKA, UST, ASAGI = 3.9, 1.5, math.radians(4)  # kamera drone'un arkasında/üstünde; drone karenin biraz altında kalır


class Konum:
    """SIM_STATE örnekleri; varış zamanındaki küçük oynamalar 50 Hz'lik düzenli takvime oturtulur."""
    def __init__(self):
        self.t, self.d = collections.deque(maxlen=200), collections.deque(maxlen=200)
        threading.Thread(target=self._dinle, daemon=True).start()

    def _dinle(self):
        from pymavlink import mavutil
        m = mavutil.mavlink_connection("udpin:127.0.0.1:14710", source_system=1, source_component=101)
        istek = 0
        while True:
            x = m.recv_match(blocking=True, timeout=1); t = time.monotonic()
            if x is None: continue
            if t - istek > 2: m.mav.command_long_send(1, 1, 511, 0, 108, 20000, 0, 0, 0, 0, 0); istek = t
            if x.get_type() != "SIM_STATE": continue
            if self.t and abs(t - self.t[-1] - .02) < .1: t = max(self.t[-1] + .001, self.t[-1] + .02 + .1 * (t - self.t[-1] - .02))
            a = [x.roll, x.pitch, x.yaw]
            if self.d: a = [o + math.remainder(b - o, 2 * math.pi) for o, b in zip(self.d[-1][3:6], a)]
            self.d.append(np.array([*s.xy(x.lat_int / 1e7, x.lon_int / 1e7), x.alt - s.EV_KOT, *a, x.ve, x.vn, -x.vd])); self.t.append(t)

    def al(self, t):
        T, D = list(self.t), list(self.d); n = min(len(T), len(D)); T, D = T[-n:], D[-n:]
        if not n: return None
        i = bisect.bisect(T, t)
        if i == 0: return D[0]
        if i == n:                          # veri gecikti: hızla ileri taşı (en çok 0,5 sn)
            r = D[-1].copy(); r[:3] += r[6:9] * min(t - T[-1], .5); return r
        u = (t - T[i - 1]) / (T[i] - T[i - 1]); return D[i - 1] * (1 - u) + D[i] * u


def kuat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy


def main():
    ort = {**os.environ, "LC_ALL": "C.UTF-8", "__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"}
    log = open(K / "veri/izle.log", "w")
    ac = lambda e, *k: subprocess.Popen(["gz", "sim", *map(str, k)], env={**ort, **e}, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    ps = [ac({"__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"}, "-s", "--headless-rendering", K / "veri/izle.sdf"),
          ac({}, "-g", "--gui-config", K / "veri/izle_gui.config")]
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    n, gel, konum = Node(), [], Konum()
    n.subscribe(Image, "/izle/goruntu", lambda m: gel.append(time.monotonic()))

    def istek(ad, m, ms=500):
        ok, c = n.request(f"/world/izle/{ad}", m, type(m), Boolean, ms); return ok and c.data

    def kare(h, ky):
        v = Pose_V()
        a = v.pose.add(name="drone"); a.position.x, a.position.y, a.position.z = h[0], h[1], h[2] + .34
        a.orientation.w, a.orientation.x, a.orientation.y, a.orientation.z = kuat(h[3], -h[4], math.pi / 2 - h[5])
        b = v.pose.add(name="goz"); b.position.x, b.position.y, b.position.z = h[0] - ARKA * math.cos(ky), h[1] - ARKA * math.sin(ky), h[2] + .34 + UST
        b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z = kuat(0, math.atan2(UST, ARKA) - ASAGI, ky)
        return istek("set_pose_vector", v) and istek("control", WorldControl(pause=True, multi_step=1))
    h = np.array([0, 0, 0, 0, 0, math.radians(s.PIST_YONU), 0, 0, 0.]); ky = math.pi / 2 - h[5]; atlanan = 0
    try:
        bit = time.time() + 60
        while len(gel) < 5:
            if time.time() > bit or any(p.poll() is not None for p in ps): raise SystemExit("HATA: Gazebo görüntü vermedi (sim/veri/izle.log)")
            kare(h, ky); time.sleep(.2)
        print("izleme hazır", flush=True); gel.clear(); t = time.monotonic()
        while True:
            t += 1 / FPS; b = t - time.monotonic()
            if b > 0: time.sleep(b)
            elif b < -.1: atlanan += int(-b * FPS); t = time.monotonic()
            if any(p.poll() is not None for p in ps): raise SystemExit("Gazebo kapandı")
            y = konum.al(t - GECIKME); h = h if y is None else y
            f = math.remainder(math.pi / 2 - h[5] - ky, 2 * math.pi)        # kamera arkaya yumuşak dolanır (en çok 60 derece/sn)
            ky += max(-1.05 / FPS, min(1.05 / FPS, f / FPS / .8))
            kare(h, ky)
    finally:
        d = np.diff(gel) * 1000
        if len(d): print(f"kare {len(d)}, aralık ms ortanca {np.median(d):.1f}, %99 {np.percentile(d, 99):.1f}, en çok {d.max():.0f}, atlanan {atlanan}", flush=True)
        for p in ps:
            try: os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError: pass
        time.sleep(3)
        for p in ps:
            try: os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError: pass


if __name__ == "__main__":
    main()
