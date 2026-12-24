#!/usr/bin/env python3
"""Canlı tespit penceresi: C++ programının son fotoğrafı; insan/valiz bulununca kutular ve yakın görüntü. Yalnızca gozcu çıktısını okur."""
import csv, sys, time
from pathlib import Path
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
D, W, H = Path(sys.argv[1]), 720, 405
F = lambda b: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", b)
RENK = {"insan": (255, 210, 0), "insan_yakin": (255, 210, 0), "valiz": (0, 220, 255)}


def ciz(yol, kut, ust, yakin=False):
    g = cv2.imread(str(yol)) if yol else np.zeros((H, W, 3), np.uint8)
    if g is None: return None
    if yakin and kut:
        x = np.mean([k[1] + k[3] / 2 for k in kut]); y = np.mean([k[2] + k[4] / 2 for k in kut]); w, h = 480, 270
        x0, y0 = int(np.clip(x - w / 2, 0, g.shape[1] - w)), int(np.clip(y - h / 2, 0, g.shape[0] - h)); g = g[y0:y0 + h, x0:x0 + w]
    else: x0 = y0 = 0
    o = W / g.shape[1]; im = Image.fromarray(cv2.cvtColor(cv2.resize(g, (W, H), interpolation=cv2.INTER_AREA if o < 1 else cv2.INTER_CUBIC), cv2.COLOR_BGR2RGB)); c = ImageDraw.Draw(im)
    for ad, x, y, w, h, guv in kut:
        p = 0 if yakin else 6; k = [(x - x0) * o - p, (y - y0) * o - p, (x + w - x0) * o + p, (y + h - y0) * o + p]
        c.rectangle(k, outline=RENK[ad], width=2); c.text((k[0], k[1] - 16), f"{'İNSAN' if ad != 'valiz' else 'VALİZ'} %{100 * guv:.0f}", font=F(12), fill=RENK[ad], stroke_width=2, stroke_fill=(0, 0, 0))
    c.rectangle([0, 0, W, 22], fill=(20, 20, 20)); c.text((8, 3), ust, font=F(13), fill="white")
    return cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR)


cv2.namedWindow("Tespit", cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL); cv2.resizeWindow("Tespit", W, H)
cv2.imshow("Tespit", ciz(None, [], "TESPİT: arama alanı bekleniyor")); son, goster, bas = None, None, 0
while True:
    if cv2.waitKey(100) == 27: break
    fs = sorted((D / "foto").glob("*.jpg")) if (D / "foto").exists() else []
    if len(fs) < 2: continue
    f = fs[-2]                                                 # son dosya hâlâ yazılıyor/işleniyor olabilir
    kut = {}
    try:
        for r in csv.DictReader(open(D / "tespitler.csv")):
            ad = "insan" if r["tur"].startswith("insan") else "valiz"
            k = (ad, *(float(r[a]) for a in ("px", "py", "pw", "ph")), float(r["guven"])); e = kut.setdefault(int(r["foto"]), {})
            if ad not in e or e[ad][5] < k[5]: e[ad] = k
    except (OSError, KeyError, TypeError, ValueError): pass
    iyi = max((n for n in kut if (D / "foto" / f"{n:04d}.jpg").exists()), key=lambda n: (len(kut[n]), sum(k[5] for k in kut[n].values())), default=None)
    if iyi is not None and int(time.time() / 4) % 2 or len(fs) == son and iyi is not None:      # bulunduktan sonra: 4 sn canlı, 4 sn yakın
        anahtar = ("y", iyi, len(kut[iyi])); im = lambda: ciz(D / "foto" / f"{iyi:04d}.jpg", list(kut[iyi].values()), f"BULUNDU: foto {iyi}, yakın görüntü", True)
    else:
        n = int(f.stem); anahtar = ("c", n); im = lambda: ciz(f, list(kut.get(n, {}).values()), f"A8 mini 4K, foto {n}   YOLO26 / C++")
    if anahtar != goster and (g := im()) is not None: cv2.imshow("Tespit", g); goster = anahtar
