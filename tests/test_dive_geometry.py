# tests/test_dive_geometry.py - bağımsız dalış geometrisi modülü
#
#     python3 tests/test_dive_geometry.py
#
# dive_geometry.py TAŞINABİLİR olmak için var: başka projeler onu
# kopyalayabilmeli. Bu yüzden burada test edilecek iki şey var:
#   1. Aritmetik doğru mu (ölçülen değerlere karşı kontrol edilir)
#   2. Modül GERÇEKTEN bağımsız mı (herhangi bir proje modülüne dokunmadan
#      çalışıyor mu)
#
# İkincisi kolayca bozulur: biri sonradan "şu sabiti config'den okuyuvereyim"
# der, modül sessizce projeye bağlanır ve taşınabilirliğini kaybeder.
# Bu test bunu yakalar.

from __future__ import annotations

import math
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import dive_geometry as dg

PASS = []


def check(label, cond, detail=""):
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def test_standalone():
    print("\n1) IS THE MODULE GENUINELY STANDALONE")
    # ⚠️ Onu yalnızca modülün kendi dizini sys.path'te olan AYRI bir Python
    #    sürecinde import et. config.py, states/ ve processes/ proje kökünden
    #    erişilebilir olsa bile modül onlara DOKUNMAMALI.
    # ⚠️ sys.modules'E EKLEMEK ZORUNLU. `from __future__ import annotations`
    #    ile dataclass, string anotasyonları sys.modules[cls.__module__].__dict__'e
    #    bakarak çözer. Bu kayıt olmadan
    #    "NoneType object has no attribute __dict__" hatasıyla başarısız olur.
    code = (
        "import sys, importlib.util, pathlib;"
        "p = pathlib.Path(%r) / 'dive_geometry.py';"
        "spec = importlib.util.spec_from_file_location('dg', p);"
        "m = importlib.util.module_from_spec(spec);"
        "sys.modules['dg'] = m;"
        "spec.loader.exec_module(m);"
        "forbidden = [n for n in sys.modules "
        "         if n.split('.')[0] in ('config','states','processes',"
        "                                'mavsdk','cv2','numpy','rclpy',"
        "                                'zxingcpp','qr_decoder','vehicle','telemetry')];"
        "print('FORBIDDEN:', forbidden);"
        "print('TRIGGER:', m.trigger_distance_m("
        "  m.DiveProfile(120.0, 40.0, 55.0, 45.0)))"
    ) % ROOT
    r = subprocess.run([sys.executable, "-c", code], capture_output=True,
                       text=True, cwd=os.path.dirname(ROOT))
    output = (r.stdout or "") + (r.stderr or "")
    check("imported cleanly in a separate process", r.returncode == 0,
          output.strip().splitlines()[-1] if output.strip() else "")
    check("pulled in NO project or heavy dependency", "FORBIDDEN: []" in output,
          [l for l in output.splitlines() if l.startswith("FORBIDDEN")][:1])


def test_trigger_distance():
    print("\n2) TRIGGER DISTANCE - against measured values")
    p = dg.DiveProfile(entry_altitude_m=120.0, decode_altitude_m=40.0,
                       pitch_deg=55.0, path_angle_deg=45.0)
    t = dg.trigger_distance_m(p)
    # d_bore = 40/tan(55) = 28.00 ; d_dive = 80/tan(45) = 80.00
    check("trigger = d_dive + d_bore", abs(t - 108.0) < 0.05, "%.3f m" % t)

    # ⚠️ ESKİ, YANLIŞ TÜRETME: entry/tan(pitch) = 120/tan(55) = 84 m.
    #    Ölçüldü: o tetikle uçak 40 m irtifaya 3.9 m kalmışken vardı ve hedef
    #    karenin ALTINDA kaldı. Bu kontrol iki değeri birbirinden ayrı kilitler,
    #    böylece hiçbiri diğerine kayamaz.
    old = 120.0 / math.tan(math.radians(55.0))
    check("clearly different from the old (wrong) derivation", abs(t - old) > 20.0,
          "new %.1f vs old %.1f m" % (t, old))


def test_path_angle_recovered_from_log():
    print("\n3) PATH ANGLE RECOVERED FROM A FLIGHT LOG")
    # Gerçek bir uçuştan: 80.1 m yer boyunca 80.0 m alçalma.
    g = dg.effective_path_angle_deg(80.0, 80.1)
    check("the measured log gives 45 degrees", abs(g - 45.0) < 0.2,
          "%.2f degrees" % g)
    # ⚠️ Komut edilen pitch 55'ti. Bu, ikisinin FARKLI olduğunu kilitler:
    #    o farkı görmemek 42.5 m'lik ıskalamanın kök nedeniydi.
    check("clearly different from the commanded pitch (55)", abs(g - 55.0) > 5.0,
          "difference %.1f degrees" % abs(g - 55.0))


def test_target_stays_in_frame():
    print("\n4) TARGET STAYS IN FRAME THROUGHOUT THE DIVE")
    cam = dg.CameraGeometry.from_hfov_and_aspect(51.28, 1920, 1080)
    check("VFOV derived from the aspect ratio", abs(cam.vfov_deg - 30.22) < 0.05,
          "%.2f degrees" % cam.vfov_deg)

    p = dg.DiveProfile(120.0, 40.0, 55.0, 45.0)
    hi, lo = dg.visible_altitude_band(cam, p, floor_altitude_m=30.0)
    check("visible without a gap from entry (120) to the floor (30)",
          hi >= 119.0 and lo <= 30.5, "%.1f m -> %.1f m" % (hi, lo))

    # Okuma irtifasında tam olarak optik eksen üzerinde durmalı.
    remaining = dg.trigger_distance_m(p) - (120.0 - 40.0) / math.tan(math.radians(45.0))
    los = dg.line_of_sight_deg(40.0, remaining)
    check("at decode altitude, LOS = pitch (boresight)",
          abs(los - 55.0) < 0.5, "LOS %.2f vs pitch 55.0" % los)


def test_ground_footprint():
    print("\n5) GROUND FOOTPRINT - the 'target ended up underneath us' bug")
    cam = dg.CameraGeometry.from_hfov_and_aspect(51.28, 1920, 1080)
    near, far = dg.ground_footprint_m(cam, pitch_deg=51.7, altitude_m=40.0)
    check("at 40 m the camera sees from 17 to 54 m",
          16.0 < near < 19.0 and 52.0 < far < 56.0,
          "%.1f - %.1f m" % (near, far))
    # Eski tetikle hedef 3.9 m öndeydi -> yakın kenarın dışında
    check("a target 3.9 m ahead is OUTSIDE the frame (the measured case)",
          3.9 < near, "target at 3.9 m, near edge %.1f m" % near)


def test_validation():
    print("\n6) ARE INVALID INPUTS REJECTED (false-positive guard)")
    for name, kw in (
        ("pitch 0",        dict(entry_altitude_m=120, decode_altitude_m=40,
                                pitch_deg=0.0, path_angle_deg=45)),
        ("decode > entry", dict(entry_altitude_m=40, decode_altitude_m=120,
                                pitch_deg=55, path_angle_deg=45)),
        ("path 90",        dict(entry_altitude_m=120, decode_altitude_m=40,
                                pitch_deg=55, path_angle_deg=90.0)),
    ):
        try:
            dg.DiveProfile(**kw)
            check("%s rejected" % name, False, "it was accepted!")
        except ValueError:
            check("%s rejected" % name, True)


if __name__ == "__main__":
    test_standalone()
    test_trigger_distance()
    test_path_angle_recovered_from_log()
    test_target_stays_in_frame()
    test_ground_footprint()
    test_validation()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
