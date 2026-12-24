#!/usr/bin/env python3
"""Tespit sonucunu simülasyondaki gerçek yerlerle karşılaştırır (gozcu bu bilgiyi görmez)."""
import json, math, sys
from pathlib import Path
import saha as s
K = Path(__file__).resolve().parent
d = K / "cikti" / sys.argv[1] / "gozcu"
g, j, tamam = json.load(open(K / "sim/veri/gercek.json")), json.load(open(d / "sonuc.json")), True
for ad, m in (("insan", "manken"), ("valiz", "valiz")):
    if not j[ad]:
        print(f"  [KALDI] {ad} bulunamadı"); tamam = False; continue
    h = math.dist(s.xy(j[ad]["lat"], j[ad]["lon"]), s.xy(*g[m])); ok = h < 5; tamam &= ok
    print(f"  [{'GEÇTİ' if ok else 'KALDI'}] {ad}: hata {h:.2f} m, {j[ad]['foto_sayisi']} fotoğrafta, en yüksek güven {j[ad]['en_yuksek_guven']:.2f}, {j[ad]['lat']:.6f},{j[ad]['lon']:.6f}")
for ad, alan, m in (("üst giysi", ("insan", "ust_giysi"), "ust"), ("alt giysi", ("insan", "alt_giysi"), "alt"), ("valiz rengi", ("valiz", "renk"), "valiz_renk")):
    r = (j[alan[0]] or {}).get(alan[1]); ok = bool(r) and r["renk"] == g[m]
    if m == "alt" and g["durus"] == "ayakta" and not r:
        print("  [GEÇTİ] alt giysi: belirsiz (ayakta, üstten görünmüyor)"); continue
    tamam &= ok
    print(f"  [{'GEÇTİ' if ok else 'KALDI'}] {ad}: {r['renk'] + ' (oy %%%.0f)' % (100 * r['oy_orani']) if r else 'yok'}, gerçek {g[m]}")
diger = [a for a in j["insan_adaylari"] if math.dist(s.xy(a["lat"], a["lon"]), s.xy(*g["manken"])) > 5]
print(f"  yanlış insan adayı: {len(diger)} (iki ve daha çok fotoğrafta: {sum(a['foto_sayisi'] > 1 for a in diger)}), işlenen fotoğraf {j['islenen_foto']}, fotoğraf başına {j['foto_basina_ms']['ortanca']:.0f} ms (en çok {j['foto_basina_ms']['en_cok']:.0f})")
raise SystemExit(not tamam)
