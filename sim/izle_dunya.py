#!/usr/bin/env python3
"""İzleme dünyası: pist dahil bütün saha + SITL'i birebir izleyen drone. Yalnızca görüntü içindir; tespit bunu kullanmaz."""
import math, re
from pathlib import Path
import cv2, numpy as np
import dunya_uret as d
s, kot, K = d.s, d.kot, d.K
X0, Y0, BOY, N = -700.0, -460.0, 1235.0, 101
IRIS = Path.home() / "ardupilot_gazebo/models/iris_with_standoffs/meshes"
OLCEK = 1.8                                    # Iris 0,55 m; 6,4 kg'lık araca yakın görünsün diye büyütülür (temsili)


def zemin():
    u = np.linspace(0, 1, N); x, y = np.meshgrid(X0 + u * BOY, Y0 + u * BOY)
    z = kot(*s.ll(x.ravel(), y.ravel())).reshape(N, N) - s.EV_KOT
    gy, gx = np.gradient(z, BOY / (N - 1))
    with open(K / "veri/genis.obj", "w") as f:
        f.write("mtllib genis.mtl\nusemtl genis\n")
        for p in zip(x.ravel(), y.ravel(), z.ravel()): f.write("v %.3f %.3f %.3f\n" % p)
        for j in range(N):
            for i in range(N): f.write(f"vt {u[i]:.6f} {u[j]:.6f}\n")
        for a, b in zip(gx.ravel(), gy.ravel()): f.write("vn %.5f %.5f %.5f\n" % tuple(np.array([-a, -b, 1]) / math.sqrt(a * a + b * b + 1)))
        for j in range(N - 1):
            for i in range(N - 1):
                a = j * N + i + 1
                for u3 in ((a, a + 1, a + N + 1), (a, a + N + 1, a + N)): f.write("f " + " ".join(f"{k}/{k}/{k}" for k in u3) + "\n")
    (K / "veri/genis.mtl").write_text("newmtl genis\nKa 0 0 0\nKd 1 1 1\nKs 0 0 0\nmap_Kd genis.png\n")
    n, r = 8192, np.random.default_rng(1)
    g = cv2.resize(cv2.imread(str(K / "veri/naip_genis.jpg")), (n, n), interpolation=cv2.INTER_CUBIC).astype(np.float32)
    doku = sum(a * cv2.resize(r.standard_normal((n // k, n // k), np.float32), (n, n), interpolation=cv2.INTER_LINEAR) for k, a in ((1, .05), (4, .05)))
    cv2.imwrite(str(K / "veri/genis.png"), np.clip(g * (1.2 * (1 + doku))[..., None], 0, 255).astype(np.uint8))


def main():
    if not (K / "veri/genis.png").exists():
        zemin()
    kaynak = (K / "veri/dunya.sdf").read_text()              # manken ve valiz tespit dünyasıyla aynı
    hedef = "".join(re.search(rf'<model name="{m}">.*?</model>\n', kaynak, re.S).group(0) for m in ("manken", "valiz"))
    o, gor = OLCEK, []
    g = lambda ad, uri, p: gor.append(f'<visual name="{ad}"><pose>{p}</pose><geometry><mesh><uri>{IRIS / uri}</uri><scale>{o} {o} {o}</scale></mesh></geometry></visual>')
    g("govde", "iris.dae", "0 0 0 0 0 0")
    for i, (x, y) in enumerate(((.13, -.22), (-.13, .2), (.13, .22), (-.13, -.2))):
        gor.append(f'<visual name="disk{i}"><transparency>.65</transparency><cast_shadows>false</cast_shadows><pose>{x * o} {y * o} {.025 * o} 0 0 0</pose><geometry><cylinder><radius>{.125 * o}</radius><length>.004</length></cylinder></geometry>'
                   '<material><ambient>.1 .1 .1 1</ambient><diffuse>.15 .15 .15 1</diffuse></material></visual>')
        gor.append(f'<visual name="ayak{i}"><pose>{x * o * .95} {y * o} {-.1 * o} 0 0 0</pose><geometry><cylinder><radius>.01</radius><length>{.18 * o}</length></cylinder></geometry><material><diffuse>.1 .1 .1 1</diffuse></material></visual>')
    gor.append(f'<visual name="kit"><pose>-.03 0 {-.09 * o} 0 0 0</pose><geometry><box><size>.24 .17 .11</size></box></geometry><material><ambient>.8 .05 .05 1</ambient><diffuse>.85 .05 .05 1</diffuse></material></visual>')
    gor.append(f'<visual name="a8"><pose>{.16 * o} 0 {-.07 * o} 0 0 0</pose><geometry><box><size>.06 .06 .08</size></box></geometry><material><diffuse>.05 .05 .05 1</diffuse></material></visual>')
    (K / "veri/izle.sdf").write_text(f"""<?xml version="1.0"?><sdf version="1.9"><world name="izle">
<physics name="p" type="ignored"><max_step_size>0.01</max_step_size><real_time_factor>0</real_time_factor></physics><gravity>0 0 0</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>   <!-- set_pose bunsuz uygulanmaz -->
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<scene><ambient>.55 .55 .55 1</ambient><background>.6 .75 .95 1</background><shadows>true</shadows><grid>false</grid></scene>
<light type="directional" name="gunes"><cast_shadows>true</cast_shadows><pose>0 0 300 0 0 0</pose><diffuse>.9 .88 .82 1</diffuse><specular>.1 .1 .1 1</specular><direction>-.45 .35 -.82</direction></light>
<model name="ufuk"><static>true</static><pose>-80 160 -45 0 0 0</pose><link name="l"><visual name="v"><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>12000 12000</size></plane></geometry><material><ambient>.2 .26 .14 1</ambient><diffuse>.2 .26 .14 1</diffuse></material></visual></link></model>
<model name="zemin"><static>true</static><link name="l"><visual name="v">{d.mesh(K / 'veri/genis.obj', K / 'veri/genis.png')}</visual></link></model>
{hedef}<model name="drone"><static>false</static><pose>0 0 .3 0 0 0</pose><link name="l"><inertial><mass>6.389</mass></inertial>{''.join(gor)}</link></model>
<model name="goz"><static>true</static><pose>-4 0 2 0 0 0</pose><link name="l"><sensor name="k" type="camera"><always_on>1</always_on><update_rate>100</update_rate><topic>/izle/goruntu</topic><camera><horizontal_fov>1.3</horizontal_fov><image><width>1920</width><height>1032</height><format>R8G8B8</format><anti_aliasing>4</anti_aliasing></image><clip><near>.2</near><far>8000</far></clip></camera></sensor></link></model>
</world></sdf>""")
    (K / "veri/izle_gui.config").write_text("""<?xml version="1.0"?>
<window><width>1920</width><height>1080</height><menus><drawer default="false"></drawer></menus><dialog_on_exit>false</dialog_on_exit></window>
<plugin filename="ImageDisplay" name="Takip kamerası"><gz-gui><title>Takip kamerası</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
<topic>/izle/goruntu</topic><topic_picker>false</topic_picker></plugin>
""")


if __name__ == "__main__":
    main()
