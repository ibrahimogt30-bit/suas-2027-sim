#!/usr/bin/env python3
"""2 numaralı arama alanının Gazebo dünyası: gerçek arazi (USGS DEM) + hava fotoğrafı (NAIP), manken, valiz, 4K kamera.

Dünya ekseni: x doğu, y kuzey, z yukarı; orijin kalkış noktası (saha.EV, 211 m).
"""
import argparse, json, math, sys
from pathlib import Path
import cv2, numpy as np
K = Path(__file__).resolve().parent
sys.path.insert(0, str(K.parent))
import saha as s
from arazi import kot

X0, Y0, BOY = 163.6, -97.9, 300.0            # naip.jpg'nin kapladığı kare (m)
HFOV = math.radians(81)                       # SIYI A8 mini, yatay

RENK = {"kırmızı": (190, 25, 25), "mavi": (35, 60, 150), "sarı": (225, 200, 30), "beyaz": (225, 225, 225), "turuncu": (230, 110, 20), "siyah": (25, 25, 25)}


def zemin():
    n = 61
    u = np.linspace(0, 1, n)
    x, y = np.meshgrid(X0 + u * BOY, Y0 + u * BOY)
    z = kot(*s.ll(x.ravel(), y.ravel())).reshape(n, n) - s.EV_KOT
    with open(K / "veri/zemin.obj", "w") as f:
        f.write("mtllib zemin.mtl\nusemtl zemin\n")
        for a, b, c in zip(x.ravel(), y.ravel(), z.ravel()):
            f.write(f"v {a:.3f} {b:.3f} {c:.3f}\n")
        for j in range(n):
            for i in range(n):
                f.write(f"vt {u[i]:.6f} {u[j]:.6f}\n")
        gy, gx = np.gradient(z, BOY / (n - 1))
        for a, b in zip(gx.ravel(), gy.ravel()):
            f.write("vn %.5f %.5f %.5f\n" % tuple(np.array([-a, -b, 1]) / math.sqrt(a * a + b * b + 1)))
        for j in range(n - 1):
            for i in range(n - 1):
                a = j * n + i + 1
                f.write("".join("f " + " ".join(f"{k}/{k}/{k}" for k in u3) + "\n" for u3 in ((a, a + 1, a + n + 1), (a, a + n + 1, a + n))))
    (K / "veri/zemin.mtl").write_text("newmtl zemin\nKa 0 0 0\nKd 1 1 1\nKs 0 0 0\nmap_Kd zemin.png\n")
    # NAIP ~60 cm/piksel; 3,7 cm/piksele büyütülüp çim dokusu eklenir (fotoğrafta bu ayrıntı yok)
    N, r = 8192, np.random.default_rng(1)
    g = cv2.resize(cv2.imread(str(K / "veri/naip.jpg")), (N, N), interpolation=cv2.INTER_CUBIC).astype(np.float32)
    doku = sum(a * cv2.resize(r.standard_normal((N // k, N // k), np.float32), (N, N), interpolation=cv2.INTER_LINEAR)
               for k, a in ((1, .05), (4, .09), (16, .06)))
    cv2.imwrite(str(K / "veri/zemin.png"), np.clip(g * (1.25 * (1 + doku))[..., None], 0, 255).astype(np.uint8))


def giydir(ust, alt):
    """Mankenin dokusunda sarı/siyah ceketi ve gri pantolonu istenen renge boyar."""
    d = K / "modeller/Rescue_Randy/materials/textures"
    g = cv2.imread(str(d / "rescue_randy_albedo.png"))[..., :3]
    h, sat, v = cv2.split(cv2.cvtColor(g, cv2.COLOR_BGR2HSV))
    ceket = ((h > 24) & (h < 45) & (sat > 90)) | (v < 75)
    pantolon = (sat < 45) & (v >= 75) & (v < 185)
    c = g.astype(np.float32)
    for m, renk, parlak in ((ceket, ust, .85), (pantolon, alt, None)):
        l = np.full(v.shape, parlak, np.float32) if parlak else np.clip(v / 140, .5, 1.3).astype(np.float32)
        c = np.where(m[..., None], np.array(renk[::-1], np.float32) * l[..., None], c)
    cv2.imwrite(str(d / "giysi.png"), np.clip(c, 0, 255).astype(np.uint8))


def mesh(uri, doku):
    return (f"<geometry><mesh><uri>{uri}</uri></mesh></geometry><material><diffuse>1 1 1</diffuse><specular>.1 .1 .1</specular>"
            f"<pbr><metal><albedo_map>{doku}</albedo_map><metalness>0</metalness><roughness>.9</roughness></metal></pbr></material>")


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--manken", type=float, nargs=2, default=(300, 70), help="doğu, kuzey (m)")
    a.add_argument("--durus", choices=["yatan", "ayakta"], default="yatan")
    a.add_argument("--yon", type=float, default=35, help="derece")
    a.add_argument("--ust", choices=RENK, default="kırmızı"); a.add_argument("--alt", choices=RENK, default="mavi")
    a.add_argument("--valiz", choices=["mavi", "mor"], default="mavi")
    a = a.parse_args()
    if not (K / "veri/zemin.png").exists():
        zemin()
    giydir(RENK[a.ust], RENK[a.alt])
    V = {'mavi': 'Suitcase1', 'mor': 'Suitcase2'}[a.valiz]
    z = lambda x, y: float(kot(*s.ll(x, y))[0]) - s.EV_KOT
    mx, my = a.manken
    vx, vy = mx + 2.5, my - 1.5
    yaw = math.radians(a.yon)
    mp = f"{mx} {my} {z(mx, my) + .18} 0 {-math.pi / 2} {yaw}" if a.durus == "yatan" else f"{mx} {my} {z(mx, my)} 0 0 {yaw}"
    M = K / "modeller"
    (K / "veri/dunya.sdf").write_text(f"""<?xml version="1.0"?><sdf version="1.9"><world name="suas">
<physics name="p" type="ignored"><max_step_size>0.02</max_step_size><real_time_factor>0</real_time_factor></physics>
<gravity>0 0 0</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>.55 .55 .55 1</ambient><background>.6 .75 .95 1</background><shadows>true</shadows><grid>false</grid></scene>
<light type="directional" name="gunes"><cast_shadows>true</cast_shadows><pose>300 50 200 0 0 0</pose><diffuse>.9 .88 .82 1</diffuse><specular>.1 .1 .1 1</specular><direction>-.45 .35 -.82</direction></light>
<model name="zemin"><static>true</static><link name="l"><visual name="v">{mesh(K / 'veri/zemin.obj', K / 'veri/zemin.png')}</visual></link></model>
<model name="manken"><static>true</static><pose>{mp}</pose><link name="l"><visual name="v">{mesh(M / 'Rescue_Randy/meshes/rescue_randy.dae', M / 'Rescue_Randy/materials/textures/giysi.png')}</visual></link></model>
<model name="valiz"><static>true</static><pose>{vx} {vy} {z(vx, vy) + .16} 0 {math.pi / 2} {yaw + 1}</pose><link name="l"><visual name="v">{mesh(M / f'{V}/meshes/{V}.obj', M / f'{V}/meshes/{V}_Diffuse.png')}</visual></link></model>
<model name="kamera"><static>false</static><pose>300 50 50 0 {math.pi / 2} 0</pose><link name="l"><sensor name="a8" type="camera"><topic>/a8/ham</topic><always_on>1</always_on><update_rate>50</update_rate>
<camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>3840</width><height>2160</height><format>R8G8B8</format><anti_aliasing>4</anti_aliasing></image><clip><near>.5</near><far>600</far></clip></camera></sensor></link></model>
</world></sdf>""")
    # Yalnızca sonradan hata ölçmek için; tespit programı bu dosyayı okumaz.
    o = .9 if a.durus == "yatan" else 0             # model orijini ayaklarda / valizin tabanında; merkeze kaydır
    json.dump({"manken": s.ll(mx - o * math.cos(yaw), my - o * math.sin(yaw)),
               "valiz": s.ll(vx + .385 * math.cos(yaw + 1), vy + .385 * math.sin(yaw + 1)), "ust": a.ust, "alt": a.alt, "valiz_renk": a.valiz, "durus": a.durus},
              open(K / "veri/gercek.json", "w"), ensure_ascii=False)


if __name__ == "__main__":
    main()
