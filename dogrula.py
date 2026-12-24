#!/usr/bin/env python3
"""Uçuşu otopilotun .BIN kaydındaki gerçek (SIM) konumdan bağımsız doğrular; harita çizer."""
import math, sys
from pathlib import Path
import numpy as np
from pymavlink import mavutil
from shapely.geometry import LineString, Point
from shapely import prepare, contains_xy
import rota, saha as s
from arazi import kot


def oku(yol):
    m, sim, mod, olay, bat = mavutil.mavlink_connection(str(yol)), [], [], [], []
    while (x := m.recv_match(type=["SIM", "MODE", "ERR", "BAT", "MSG"])) is not None:
        t = x.get_type()
        if t == "SIM":
            sim.append((x.TimeUS / 1e6, x.Lat, x.Lng, x.Alt))
        elif t == "MODE":
            mod.append((x.TimeUS / 1e6, x.Mode))
        elif t == "ERR" and x.ECode:
            olay.append((x.TimeUS / 1e6, x.Subsys, x.ECode))
        elif t == "BAT" and x.Inst == 0:
            bat.append((x.TimeUS / 1e6, x.Volt, x.Curr, x.CurrTot, x.RemPct))
        elif t == "MSG" and "sonlandirildi" in x.Message:
            olay.append((x.TimeUS / 1e6, "LUA", "90 sn bağlantı yok, motorlar kapatıldı"))
    return np.array(sim), mod, olay, np.array(bat)


MODLAR = {3: "AUTO", 6: "RTL", 9: "LAND"}


def ariza_ozeti(sim, mod, hata, bat):
    """Arıza denemesi: ne zaman ne oldu, araç nerede durdu."""
    x, y = s.xy(sim[:, 1], sim[:, 2])
    hava = np.flatnonzero(sim[:, 3] - s.EV_KOT > 1)
    t0 = sim[hava[0], 0]
    ol = [(a, "mod " + MODLAR.get(b, str(b))) for a, b in mod if a > t0] + [(h[0], f"hata kaydı {h[1]}/{h[2]}") for h in hata if h[0] > t0]
    for a, b in sorted(ol):
        i = np.searchsorted(sim[:, 0], a) - 1
        pct = bat[min(np.searchsorted(bat[:, 0], a), len(bat) - 1), 4]
        print(f"  {a - t0:6.1f} sn  {b:45s} eve {np.hypot(x[i], y[i]):4.0f} m, irtifa {sim[i, 3] - s.EV_KOT:3.0f} m, batarya %{pct:.0f}")
    print(f"  {sim[hava[-1], 0] - t0:6.1f} sn  yerde; eve uzaklık {np.hypot(x[-1], y[-1]):.2f} m, batarya %{bat[-1, 4]:.0f}, {bat[-1, 1]:.1f} V")


def main(ad, ariza=False):
    d = Path(__file__).resolve().parent / "cikti" / ad
    kayit = max((d / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
    sim, mod, hata, bat = oku(kayit)
    if ariza:
        return ariza_ozeti(sim, mod, hata, bat) or True
    x, y = s.xy(sim[:, 1], sim[:, 2])
    t, yer = sim[:, 0], sim[:, 3] - s.EV_KOT
    hava = yer > 1
    i0, i1 = np.argmax(hava), len(hava) - 1 - np.argmax(hava[::-1])
    P = rota.poligon(s.UCUS_SINIRI); prepare(P)
    agl = sim[:, 3] - kot(sim[:, 1], sim[:, 2])
    # her tur için her noktaya en yakın geçiş: noktalar sırayla aranır
    nk = [(*s.xy(a, o), h) for a, o, h in rota.NOKTALAR]
    sapma, son, bitis = [], i0, []
    for _ in range(rota.TUR):
        for nx, ny, nh in nk:
            u = np.sqrt((x[son:i1] - nx) ** 2 + (y[son:i1] - ny) ** 2 + (yer[son:i1] - nh) ** 2)
            yakin = np.flatnonzero(u < s.WP_TOLERANS)
            if not len(yakin):
                sapma.append(np.inf); continue
            j = yakin[0]
            while j + 1 < len(u) and u[j + 1] <= u[j]:
                j += 1
            sapma.append(u[j]); son += j
        bitis.append(t[son])
    son_tur = son
    tarama = [(*s.xy(a, o), h) for a, o, h in rota.tarama()]
    for nx, ny, nh in tarama:              # tarama uçları: turlardan sonra, sırayla
        yakin = np.flatnonzero(np.sqrt((x[son:i1] - nx) ** 2 + (y[son:i1] - ny) ** 2 + (yer[son:i1] - nh) ** 2) < s.WP_TOLERANS / 2)
        if not len(yakin):
            sapma.append(np.inf); continue
        son += yakin[0]
    A1, A2 = rota.poligon(s.ARAMA_1), rota.poligon(s.ARAMA_2)
    genis = 2 * 45 * math.tan(math.radians(40.5))   # en alçak AGL (~45 m) için kamera izi, A8 mini 81 derece
    kapsama = LineString(np.c_[x[son_tur:son], y[son_tur:son]]).buffer(genis / 2).intersection(A2).area / A2.area
    b0, b1 = bat[np.searchsorted(bat[:, 0], t[i0]) - 1], bat[min(np.searchsorted(bat[:, 0], t[i1]), len(bat) - 1)]
    ts = t[i0:i1 + 1]
    pay = min(P.exterior.distance(Point(a, b)) for a, b in zip(x[i0:i1:5], y[i0:i1:5]))
    yatay = np.hypot(x, y)
    uzak = np.zeros(len(t), bool); uzak[i0:i1 + 1] = True; uzak &= yatay > 500 * s.FT
    yol = np.hypot(np.diff(x[i0:i1]), np.diff(y[i0:i1])).sum()
    sure = (ts[-1] - ts[0]) / 60
    sapma = np.array(sapma)
    inis = np.hypot(x[i1], y[i1])
    print(f"Kayıt: {kayit.relative_to(d.parent)}")
    print(f"  uçuş {sure:.1f} dk, yol {yol / 1000:.1f} km, turların sonu {(bitis[-1] - ts[0]) / 60:.1f} dk, tur ort. hız {yol / (ts[-1] - ts[0]):.1f} m/s")
    print(f"  nokta sapması en çok {sapma.max():.1f} m (izin {s.WP_TOLERANS:.1f}), sınıra en az {pay:.1f} m")
    print(f"  AGL {agl[uzak].min() / s.FT:.0f}-{agl[uzak].max() / s.FT:.0f} ft, iniş hatası {inis:.2f} m, 45 dk'dan kalan {45 - sure:.1f} dk")
    print(f"  batarya %{b0[4]:.0f} -> %{b1[4]:.0f}, {b1[3] / 1000:.1f} Ah, iniş gerilimi {b1[1]:.1f} V, tarama kapsaması %{kapsama * 100:.0f}, tarama sonu {(t[son] - ts[0]) / 60:.1f} dk")
    k = {
        "bütün nokta geçişleri 100 ft içinde": np.isfinite(sapma).all(),
        "uçuş sınırı hiç aşılmadı": contains_xy(P, x[i0:i1], y[i0:i1]).all(),
        "AGL 150-400 ft (pistten >500 ft uzakta)": (agl[uzak] >= s.AGL_MIN).all() and (agl[uzak] <= s.AGL_MAX).all(),
        "havada hep AUTO modunda": all(g == 3 for a, g in mod if ts[0] < a < ts[-1]) and [g for a, g in mod if a <= ts[0]][-1] == 3,
        "otopilot hata kaydı yok": not [h for h in hata if ts[0] < h[0] < ts[-1]],
        "iniş kalkış noktasına 3 m içinde": inis < 3,
        f"{rota.TUR} tur bitmeden 2. alana girilmedi": not contains_xy(A2, x[i0:son_tur], y[i0:son_tur]).any(),
        "1. alana hiç girilmedi": not contains_xy(A1, x[i0:i1], y[i0:i1]).any(),
        "2. alanın tamamı tarandı": kapsama > .999, "inişte batarya >= %20": b1[4] >= 20, "45 dk içinde": sure < 45,
    }
    for a, b in k.items():
        print("  [GEÇTİ]" if b else "  [KALDI]", a)
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    f, (e, g) = plt.subplots(1, 2, figsize=(14, 6.5), width_ratios=[1, 1.1])
    for n, r, l in ((s.UCUS_SINIRI, "#c0392b", "Uçuş sınırı"), (s.ARAMA_1, "#d4a017", "Arama alanları"), (s.ARAMA_2, "#d4a017", None)):
        e.plot(*zip(*[s.xy(*p) for p in n + n[:1]]), color=r, label=l)
    e.plot(x[i0:i1], y[i0:i1], color="#1f5fa8", lw=.7, label="Uçulan yol"); e.plot(0, 0, "k^", label="Kalkış/iniş")
    for i, (a, b, _) in enumerate(nk, 1): e.annotate(str(i), (a, b), xytext=(4, 4), textcoords="offset points", fontsize=8)
    e.set(aspect="equal", xlabel="Doğu (m)", ylabel="Kuzey (m)", title="Uçulan yol"); e.legend(fontsize=8)
    g.plot((ts - ts[0]) / 60, agl[i0:i1 + 1] / s.FT, color="#1f5fa8", lw=.8)
    for h in (150, 400): g.axhline(h, color="#c0392b", ls="--", lw=1)
    g.set(xlabel="Uçuş süresi (dk)", ylabel="Arazi üstü irtifa (ft)", title="İrtifa ve 150/400 ft sınırları", ylim=(0, 430))
    f.tight_layout(); f.savefig(d / "ucus.png", dpi=110)
    return all(k.values())


if __name__ == "__main__":
    raise SystemExit(not main(sys.argv[1] if len(sys.argv) > 1 else "ucus", "--ariza" in sys.argv))
