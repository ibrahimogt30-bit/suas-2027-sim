"""Saha arazi yüksekliği (USGS NED 10 m, opentopodata). İlk çalıştırmada indirir, sonra diskten okur."""
import json, time, urllib.request
from pathlib import Path
import numpy as np

YOL = Path(__file__).parent / "veri" / "dem.npz"
LAT = np.linspace(36.2100, 36.2214, 40)
LON = np.linspace(-96.0148, -96.0010, 40)


def _indir():
    n = [(a, o) for a in LAT for o in LON]
    z = []
    for i in range(0, len(n), 100):
        g = json.dumps({"locations": "|".join(f"{a:.6f},{o:.6f}" for a, o in n[i:i + 100])}).encode()
        r = urllib.request.Request("https://api.opentopodata.org/v1/ned10m", g, {"Content-Type": "application/json"})
        z += [p["elevation"] for p in json.load(urllib.request.urlopen(r, timeout=60))["results"]]
        time.sleep(1.1)
    np.savez(YOL, z=np.array(z, float).reshape(len(LAT), len(LON)))


def kot(lat, lon):
    """MSL arazi kotu (m), çift doğrusal ara değerleme."""
    if not YOL.exists():
        _indir()
    global _Z
    try:
        z = _Z
    except NameError:
        z = _Z = np.load(YOL)["z"]
    lat, lon = np.atleast_1d(lat).astype(float), np.atleast_1d(lon).astype(float)
    i = np.clip((lat - LAT[0]) / (LAT[1] - LAT[0]), 0, len(LAT) - 1.001)
    j = np.clip((lon - LON[0]) / (LON[1] - LON[0]), 0, len(LON) - 1.001)
    a, b = i.astype(int), j.astype(int)
    u, v = i - a, j - b
    return (z[a, b] * (1 - u) * (1 - v) + z[a + 1, b] * u * (1 - v) + z[a, b + 1] * (1 - u) * v + z[a + 1, b + 1] * u * v)
