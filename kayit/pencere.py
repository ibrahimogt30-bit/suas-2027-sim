#!/usr/bin/env python3
"""Kayıt ekranlarını kurar: 1. monitör QGC, 2. monitör Gazebo ve sağ altında tespit penceresi. Pencereler açıldıkça yerleştirir; üçü hazır olunca 'yerleşti' yazar."""
import sys, time
from Xlib import X, Xatom, display
from Xlib.protocol import event
YER = {"qgc": (0, 0, 1920, 1080), "gazebo": (1920, 0, 1920, 1080), "tespit": (3840 - 732, 1080 - 417, 720, 405)}
d = display.Display(); kok = d.screen().root; A = d.intern_atom


def adi(w):
    try:
        n = w.get_full_property(A("_NET_WM_NAME"), 0); n = n.value.decode(errors="ignore") if n else (w.get_wm_name() or "")
        c = " ".join(w.get_wm_class() or ()); g = w.get_geometry()
    except Exception: return None
    if n == "Tespit": return "tespit"
    if "QGroundControl" in c + n and g.width > 500: return "qgc"
    if ("gz" in c.lower() or "Gazebo" in n) and g.width > 300: return "gazebo"


def ileti(w, tip, *v):
    e = event.ClientMessage(window=w, client_type=A(tip), data=(32, (list(v) + [0] * 5)[:5]))
    kok.send_event(e, event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)


def yerlestir(w, k, ust):
    x, y, g, h = k
    w.change_property(A("_MOTIF_WM_HINTS"), A("_MOTIF_WM_HINTS"), 32, [2, 0, 0, 0, 0])            # çerçevesiz
    ileti(w, "_NET_WM_STATE", 0, A("_NET_WM_STATE_MAXIMIZED_VERT"), A("_NET_WM_STATE_MAXIMIZED_HORZ"), 1)
    ileti(w, "_NET_WM_STATE", 0, A("_NET_WM_STATE_FULLSCREEN"), 0, 1)
    ileti(w, "_NET_MOVERESIZE_WINDOW", 10 | 0xF00 | 0x2000, x, y, g, h)                            # static gravity
    if ust: ileti(w, "_NET_WM_STATE", 1, A("_NET_WM_STATE_ABOVE"), 0, 1)
    if ust: ileti(w, "_NET_ACTIVE_WINDOW", 2, X.CurrentTime, 0)
    else: ileti(w, "_NET_WM_STATE", 1, A("_NET_WM_STATE_FULLSCREEN"), 0, 1)                      # üst çubuğu da örter
    d.flush()


son, tamam = time.time() + 180, 0
while time.time() < son:
    L = kok.get_full_property(A("_NET_CLIENT_LIST"), Xatom.WINDOW); bul = {}
    for i in (L.value if L else []):
        w = d.create_resource_object("window", i); a = adi(w)
        if a: bul[a] = w
    dogru = True
    for a in ("qgc", "gazebo", "tespit"):
        if a not in bul: dogru = False; continue
        try:
            g = bul[a].get_geometry(); p = kok.translate_coords(bul[a], 0, 0); p = (abs(p.x), abs(p.y))
        except Exception: dogru = False; continue
        if max(abs(p[0] - YER[a][0]), abs(p[1] - YER[a][1]), abs(g.width - YER[a][2]), abs(g.height - YER[a][3])) > 3:
            dogru = False; yerlestir(bul[a], YER[a], a == "tespit"); print(a, p, g.width, g.height, "->", YER[a], flush=True)
    tamam = tamam + 1 if dogru else 0
    if tamam == 3:
        for a in ("qgc", "gazebo"): ileti(bul[a], "_NET_ACTIVE_WINDOW", 2, X.CurrentTime, 0); d.flush(); time.sleep(.5)
        ileti(bul["tespit"], "_NET_ACTIVE_WINDOW", 2, X.CurrentTime, 0); d.flush(); print("yerleşti", flush=True); break
    time.sleep(1)
else:
    print("HATA: pencereler yerleşmedi, bulunan:", list(bul), flush=True); raise SystemExit(1)
