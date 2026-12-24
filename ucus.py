#!/usr/bin/env python3
"""1. adım: SITL'i Skyway Range'de başlatır, görevi ve sınırı yükler, tek komutla otonom uçurur."""
import argparse, shutil, subprocess, threading, sys, time
from pathlib import Path
from pymavlink import mavutil
import rota, saha as s

KOK = Path(__file__).resolve().parent
AP = Path.home() / "ardupilot"
M = mavutil.mavlink


def bekle(m, tip, sure, kosul=lambda x: True):
    son = time.time() + sure
    while time.time() < son:
        x = m.recv_match(type=tip, blocking=True, timeout=1)
        if x and kosul(x):
            return x
    raise TimeoutError(f"{tip} gelmedi")


def yukle(m, ogeler, tur):
    m.mav.mission_count_send(m.target_system, 1, len(ogeler), tur)
    while True:
        x = bekle(m, ["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], 15, lambda x: x.mission_type == tur)
        if x.get_type() == "MISSION_ACK":
            if x.type != 0:
                raise RuntimeError(f"Yükleme reddedildi: {x.type}")
            return
        c, f, p1, p2, p3, p4, a, o, h = ogeler[x.seq]
        m.mav.mission_item_int_send(m.target_system, 1, x.seq, f, c, 0, 1, p1, p2, p3, p4,
                                    int(round(a * 1e7)), int(round(o * 1e7)), h, tur)


def komut(m, c, *p):
    m.mav.command_long_send(m.target_system, 1, c, 0, *(list(p) + [0] * (7 - len(p))))
    return bekle(m, "COMMAND_ACK", 10, lambda x: x.command == c).result


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--hiz", type=float, default=1, help="simülasyon hızı (1 = gerçek zaman)")
    a.add_argument("--ad", default="ucus")
    a.add_argument("--no", type=int, default=0, help="SITL örnek numarası")
    a.add_argument("--varsayilan-arac", action="store_true")
    a.add_argument("--arac", default="arac_ecalc_seyir.parm", help="araç parametre dosyası")
    a.add_argument("--ruzgar", type=float, default=0)
    a.add_argument("--qgc", action="store_true", help="telemetriyi QGroundControl'e (UDP 14550) gönder")
    a.add_argument("--ariza", choices=["baglanti", "batarya"], help="güvenlik denemesi: 90. sn'de bağlantıyı kes / küçük batarya")
    a = a.parse_args()
    _, k = rota.denetle()
    if not all(k.values()):
        sys.exit("Rota denetimi kaldı; uçulmuyor.")
    d = KOK / "cikti" / a.ad
    (d / "scripts").mkdir(parents=True, exist_ok=True)
    shutil.copy(KOK / "baglanti.lua", d / "scripts")
    (d / "scripts/qgc_akici.lua").unlink(missing_ok=True)
    if a.qgc:
        shutil.copy(KOK / "sim/qgc_akici.lua", d / "scripts")
    parm = [AP / "Tools/autotest/default_params/copter.parm", KOK / "suas.parm"]
    if not a.varsayilan_arac:
        parm.append(KOK / a.arac)
    port = 14600 + a.no
    kmt = [AP / "build/sitl/bin/arducopter", "--model", "x", "--speedup", a.hiz, "--wipe", "-I", a.no, "--home",
           f"{s.EV[0]},{s.EV[1]},{s.EV_KOT},{s.PIST_YONU}", "--defaults", ",".join(map(str, parm)),
           "--serial0", f"udpclient:127.0.0.1:{port}"]
    # gozcu (C++ tespit programı) ve A8 taklidi için ayrı MAVLink hatları
    kmt += ["--serial2", f"udpclient:127.0.0.1:{14690 + a.no}", "--serial5", f"udpclient:127.0.0.1:{14700 + a.no}",
            "--serial6", f"udpclient:127.0.0.1:{14710 + a.no}"]                 # sim/izle.py (yalnızca görüntü)
    if a.qgc:
        kmt += ["--serial1", "udpclient:127.0.0.1:14550"]
    # Ekransız uçuşta yer istasyonu bu betiktir (sysid 255); --qgc ile bağlantıyı QGC'nin kendisi sağlar.
    m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=250 if a.qgc else 255)
    bagli = threading.Event(); bagli.set()

    def nabiz():
        while bagli.is_set():
            m.mav.heartbeat_send(6, 8, 0, 0, 0)
            time.sleep(min(1, 2 / a.hiz))
    sitl = subprocess.Popen(list(map(str, kmt)), cwd=d, stdout=open(d / "sitl.log", "w"), stderr=subprocess.STDOUT)
    try:
        bekle(m, "HEARTBEAT", 40, lambda x: x.get_srcComponent() == 1)
        m.target_system = 1
        threading.Thread(target=nabiz, daemon=True).start()
        for ad, v in {"SIM_WIND_SPD": a.ruzgar, "SIM_WIND_DIR": 180,   # Tulsa'da hâkim yön güney
                      **({"SIM_BATT_CAP_AH": 8, "BATT_CAPACITY": 8000, "BATT_ARM_MAH": 0} if a.ariza == "batarya" else {})}.items():
            m.mav.param_set_send(1, 1, ad.encode(), v, 9)
            bekle(m, "PARAM_VALUE", 10, lambda x: x.param_id == ad)
        n = s.UCUS_SINIRI
        yukle(m, [(5001, 0, len(n), 0, 0, 0, *p, 0) for p in n], 1)
        yukle(m, rota.gorev(), 0)
        print("Görev ve uçuş sınırı yüklendi; EKF/GPS bekleniyor", flush=True)
        if a.qgc:                          # QGC görevi bağlanırken okur; bu yüzden yüklemeden sonra açılır
            if subprocess.run(["pgrep", "-f", "QGroundControl"], stdout=subprocess.DEVNULL).returncode:
                q = max((Path.home() / "Applications").glob("QGroundControl*.AppImage"))
                subprocess.Popen([q], cwd=d, stdout=open(d / "qgc.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
            print("QGroundControl açılıyor, kalkışa 25 sn", flush=True)
            time.sleep(25)
        for id_ in (1, 33):               # sistem durumu, konum
            komut(m, 511, id_, 200000)
        m.mav.set_mode_send(1, 1, 3)
        bekle(m, "SYS_STATUS", 120, lambda x: x.onboard_control_sensors_health & (1 << 28))   # ön kontroller tamam
        son = time.time() + 120
        while True:                        # tek komut: AUTO'da ARM -> otomatik kalkış
            m.mav.set_mode_send(1, 1, 3)
            m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            # Onay mesajı yüksek hızda kaybolabilir; ARM durumu aracın HEARTBEAT'inden okunur.
            try:
                bekle(m, "HEARTBEAT", 2, lambda x: x.get_srcComponent() == 1 and x.base_mode & 128 and x.custom_mode == 3)
                break
            except TimeoutError:
                if time.time() > son:
                    raise TimeoutError("ARM olmadı")
        print("ARM + AUTO: otonom kalkış", flush=True)
        tur_son, t0, onceki, sinir = 1 + len(rota.NOKTALAR), None, 0, time.time() + 3600 / a.hiz + 120
        tur = 0
        while time.time() < sinir:
            x = m.recv_match(type=["MISSION_ITEM_REACHED", "GLOBAL_POSITION_INT", "HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=5)
            if x is None:
                raise RuntimeError("Telemetri kesildi")
            t = x.get_type()
            if t == "GLOBAL_POSITION_INT":
                onceki = x.time_boot_ms / 1000
                t0 = t0 or onceki
                if a.ariza == "baglanti" and bagli.is_set() and onceki - t0 > 90:
                    bagli.clear()
                    print("Bağlantı kesildi", flush=True)
            elif t == "MISSION_ITEM_REACHED" and x.seq == tur_son:
                tur += 1
                print(f"Tur {tur}/{rota.TUR} bitti, uçuş süresi {(onceki - t0) / 60:.1f} dk", flush=True)
            elif t == "MISSION_ITEM_REACHED" and x.seq == tur_son + 1 + len(rota.tarama()):
                print(f"2 numaralı alanın taraması bitti, {(onceki - t0) / 60:.1f} dk", flush=True)
            elif t == "STATUSTEXT" and x.severity <= 4:
                print("  [otopilot]", x.text, flush=True)
            elif t == "HEARTBEAT" and x.get_srcComponent() == 1 and t0 and onceki - t0 > 20 and not x.base_mode & 128:
                print(f"İndi, motorlar kapandı. Toplam {(onceki - t0) / 60:.1f} dk", flush=True)
                time.sleep(2)
                return
        raise TimeoutError("Uçuş süresi aşıldı")
    finally:
        bagli.clear()
        sitl.terminate()
        sitl.wait(10)


if __name__ == "__main__":
    main()
