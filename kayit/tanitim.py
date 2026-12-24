#!/usr/bin/env python3
"""tam.mp4'ten kısa video: kalkış ve tarama normal hızda, turlar hızlandırılmış. Zamanlar zaman.txt'ten."""
import subprocess, sys
from pathlib import Path
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
D = Path(sys.argv[1]); z = [(float(l.split(" ", 1)[0]), l.split(" ", 1)[1].strip()) for l in open(D / "zaman.txt") if " " in l]
t0 = next(t for t, l in z if l == "kayıt"); bul = lambda p: [t - t0 for t, l in z if p in l]
kalk, turlar, tarama, indi = bul("otonom kalkış")[0], bul("bitti, uçuş süresi"), bul("taraması bitti")[0], bul("İndi, motorlar")[0]
v = cv2.VideoCapture(str(D / "tam.mp4")); fps, n = v.get(cv2.CAP_PROP_FPS), int(v.get(cv2.CAP_PROP_FRAME_COUNT))
son = turlar[-1]; hiz = max(1, round((son - kalk - 20) / 75))
B = [(max(0, kalk - 3), kalk + 20, 1, "Otonom kalkış"), (kalk + 20, son, hiz, f"{len(turlar)} tur"), (son, tarama, 1, "Tarama ve tespit"), (tarama, indi - 12, 3, "Dönüş"), (indi - 12, indi + 2, 1, "İniş")]
F = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)


def etiket(m):
    w = int(F.getlength(m)) + 28; im = Image.new("RGB", (w, 40), (20, 20, 20)); ImageDraw.Draw(im).text((14, 5), m, font=F, fill="white"); return np.asarray(im)[..., ::-1]


p = subprocess.Popen(["gst-launch-1.0", "-q", "fdsrc", "fd=0", "!", "rawvideoparse", "width=1920", "height=1080", "format=bgr", "framerate=30/1", "!", "videoconvert", "n-threads=4", "!",
                      "nvh264enc", "preset=hq", "rc-mode=vbr", "bitrate=8000", "!", "h264parse", "!", "mp4mux", "faststart=true", "!", "filesink", f"location={D / 'tanitim.mp4'}"], stdin=subprocess.PIPE)
E = [(a, b, h, etiket(ad + (f"   {h}x hızlı" if h > 1 else ""))) for a, b, h, ad in B]; i = yaz = 0
while v.grab():
    t = i / fps; i += 1
    e = next((e for e in E if e[0] <= t < e[1]), None)
    if e is None or i % e[2]: continue
    k = v.retrieve()[1]; y = e[3]; g = k[:, 1920:].copy()             # Gazebo tam ekran, QGC sol üstte
    g[60:60 + 486, 12:12 + 864] = cv2.resize(k[:, :1920], (864, 486), interpolation=cv2.INTER_AREA); cv2.rectangle(g, (11, 59), (876, 546), (255, 255, 255), 1)
    g[1080 - 52:1080 - 12, 12:12 + y.shape[1]] = y
    p.stdin.write(g.tobytes()); yaz += 1
p.stdin.close(); p.wait()
print(f"tam.mp4 {n / fps / 60:.1f} dk, tanitim.mp4 {yaz / 30 / 60:.1f} dk (turlar {hiz}x)")
