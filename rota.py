"""Tur rotası: tanım, uçuş öncesi denetim, QGroundControl .plan ve harita çıktısı."""
import os
import json
from pathlib import Path
import numpy as np
from shapely.geometry import LineString, Polygon
import saha as s
from arazi import kot

TUR = int(os.environ.get("TUR", 5))
KALKIS_ALT = 60.0                                             # taramadan sonra dönüş irtifası
TUR_ALT = float(os.environ.get("TUR_ALT", 70)) or None        # turların sabit irtifası (en az 181 ft AGL); 0: noktalardaki değişken irtifa
# (enlem, boylam, eve göre irtifa m). Saat yönünde; resmi turun yerine geçen örnek rota.
NOKTALAR = [
    (36.21630, -96.01060, 75), (36.21760, -96.01250, 80), (36.21865, -96.01130, 85),
    (36.21930, -96.00910, 90), (36.21940, -96.00680, 90), (36.21900, -96.00440, 85),
    (36.21810, -96.00218, 80), (36.21500, -96.00218, 85), (36.21120, -96.00218, 90),
    (36.21120, -96.00500, 85), (36.21120, -96.00850, 80), (36.21300, -96.00850, 75),
]
if TUR_ALT:
    NOKTALAR = [(a, o, TUR_ALT) for a, o, _ in NOKTALAR]
# 2 numaralı arama alanı taraması: her noktada ARAZİDEN 50 m (kural en az 150 ft = 45,7 m).
# SIYI A8 mini, 81 derece yatay görüş: 50 m'den 85 m genişlik; 25 m şerit aralığı = %70 yan bindirme.
TARAMA_AGL = 50.0
SERIT_ARASI = float(os.environ.get("SERIT_ARASI", 25))
SERIT_TASMA = 15.0
HIZ = 13.0                                                    # eCalc: menzil için en verimli hız (m/s)
TARAMA_HIZ = float(os.environ.get("TARAMA_HIZ", HIZ))         # ölçüldü: 13 m/s 59,9 Wh, 10 m/s 70,1 Wh, 8 m/s 82,3 Wh


def tarama():
    """Kuzey-güney şeritler, batıdan doğuya."""
    k = np.array([s.xy(*p) for p in s.ARAMA_2])
    (x0, y0), (x1, y1) = k.min(0), k.max(0)
    n = int(np.ceil((x1 - x0) / SERIT_ARASI))
    bas = (x0 + x1) / 2 - (n - 1) * SERIT_ARASI / 2
    ys = np.array([y0 - SERIT_TASMA, y1 + SERIT_TASMA])       # arazi düzgün: yalnızca uçlarla AGL 48,6-50,8 m; ara nokta aracı yavaşlatıyor
    r = []
    for i in range(n):
        for y in (ys if i % 2 == 0 else ys[::-1]):
            p = s.ll(bas + i * SERIT_ARASI, y)
            r.append((*p, round(float(kot(*p)[0]) - s.EV_KOT + TARAMA_AGL, 1)))
    return r


def poligon(n):
    return Polygon([s.xy(*p) for p in n])


def tur_cizgisi():
    return LineString([s.xy(a, o) for a, o, _ in NOKTALAR + NOKTALAR[:1]])


def denetle():
    sinir, cizgi = poligon(s.UCUS_SINIRI), tur_cizgisi()

    def agl_ft(n):
        p = np.array([(*s.xy(a, o), h) for a, o, h in n])
        ara = np.vstack([np.linspace(p[i], p[i + 1], 60) for i in range(len(p) - 1)])
        return (s.EV_KOT + ara[:, 2] - kot(*s.ll(ara[:, 0], ara[:, 1]))) / s.FT
    agl = agl_ft(NOKTALAR + NOKTALAR[:1])
    tr = NOKTALAR[-1:] + tarama() + [(*s.EV, KALKIS_ALT)]
    tr_cizgi, tr_agl = LineString([s.xy(a, o) for a, o, _ in tr]), agl_ft(tr)
    r = {
        "tur_m": cizgi.length, "tur_mil": cizgi.length / s.MIL,
        "sinira_en_az_m": cizgi.distance(sinir.exterior),
        "arama1_m": cizgi.distance(poligon(s.ARAMA_1)), "arama2_m": cizgi.distance(poligon(s.ARAMA_2)),
        "agl_min_ft": agl.min(), "agl_max_ft": agl.max(), "nokta": len(NOKTALAR),
        "tarama_m": tr_cizgi.length, "tarama_agl_min": tr_agl.min(), "tarama_agl_max": tr_agl.max(),
        "tarama_sinira_m": tr_cizgi.distance(sinir.exterior), "tarama_arama1_m": tr_cizgi.distance(poligon(s.ARAMA_1)),
    }
    kosul = {
        "rota sınırın içinde": sinir.contains(cizgi) and sinir.contains(tr_cizgi), "sınıra pay >= 30 m": min(r["sinira_en_az_m"], r["tarama_sinira_m"]) >= 30,
        "turlar arama alanlarına girmiyor": min(r["arama1_m"], r["arama2_m"]) > 0,
        "tarama 1 numaralı alana girmiyor": r["tarama_arama1_m"] > 0,
        "AGL 150-400 ft": min(agl.min(), tr_agl.min()) >= 150 and max(agl.max(), tr_agl.max()) <= 400,
        "tur ~2 mil (+-%5)": abs(r["tur_mil"] - 2) <= .1, "en fazla 15 nokta": len(NOKTALAR) <= 15,
    }
    return r, kosul


def gorev():
    """(komut, frame, p1..p4, lat, lon, alt); 0. öğe ev konumu."""
    g = [(16, 0, 0, 0, 0, 0, *s.EV, s.EV_KOT), (22, 3, 0, 0, 0, 0, *s.EV, TUR_ALT or KALKIS_ALT)]
    g += [(16, 3, 0, 0, 0, 0, *n) for n in NOKTALAR]
    g += [(177, 2, 2, TUR - 1, 0, 0, 0, 0, 0)]                # DO_JUMP: 2. öğeye dön
    g += [(16, 3, 0, 0, 0, 0, *n) for n in tarama()]          # turlardan sonra 2 numaralı alan
    if TARAMA_HIZ != HIZ:                                     # DO_CHANGE_SPEED: taramaya girerken yavaşla, dönüşte hızlan
        i = -len(tarama())
        g[i + 1:i + 1] = [(178, 2, 1, TARAMA_HIZ, -1, 0, 0, 0, 0)]
        g += [(178, 2, 1, HIZ, -1, 0, 0, 0, 0)]
    g += [(16, 3, 0, 0, 0, 0, *s.EV, KALKIS_ALT), (21, 3, 0, 0, 0, 0, *s.EV, 0)]
    return g


def plan_yaz(yol):
    oge = [{"type": "SimpleItem", "autoContinue": True, "doJumpId": i, "command": g[0], "frame": g[1],
            "params": [*g[2:6], *g[6:9]], "AMSLAltAboveTerrain": None, "Altitude": g[8], "AltitudeMode": 1}
           for i, g in enumerate(gorev()) if i]
    json.dump({"fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
               "geoFence": {"version": 2, "circles": [], "polygons": [
                   {"version": 1, "inclusion": True, "polygon": [list(p) for p in s.UCUS_SINIRI]}]},
               "rallyPoints": {"version": 2, "points": []},
               "mission": {"version": 2, "firmwareType": 3, "vehicleType": 2, "cruiseSpeed": 13, "hoverSpeed": 13,
                           "globalPlanAltitudeMode": 1, "plannedHomePosition": [*s.EV, s.EV_KOT], "items": oge}},
              open(yol, "w"), indent=1)


def gozcu_ayar(yol):
    """C++ tespit programının (gozcu) saha bilgisi."""
    import arazi
    kot(*s.EV)
    json.dump({"ev": s.EV, "alan": s.ARAMA_2, "yatay_gorus_derece": 81, "foto_araligi_sn": 1.2,
               "arazi": {"lat": [arazi.LAT[0], arazi.LAT[-1]], "lon": [arazi.LON[0], arazi.LON[-1]], "n": len(arazi.LAT),
                         "z": np.round(arazi._Z, 2).ravel().tolist()}}, open(yol, "w"))


if __name__ == "__main__":
    r, k = denetle()
    for a, b in r.items():
        print(f"  {a:18s} {b:.2f}")
    for a, b in k.items():
        print("  [GEÇTİ]" if b else "  [KALDI]", a)
    (Path(__file__).parent / "cikti").mkdir(exist_ok=True)
    plan_yaz(Path(__file__).parent / "cikti" / "tur.plan")
    gozcu_ayar(Path(__file__).parent / "gozcu" / "ayar.json")
    raise SystemExit(not all(k.values()))
