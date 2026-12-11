# tests/test_target_coordinate.py - config'deki hedef GERÇEKTEN gz dünyasındaki
# qr_pad'i mi gösteriyor?
#
#     python3 tests/test_target_coordinate.py
#
# ⚠️ BU TEST GERÇEK BİR HATADAN SONRA YAZILDI (2026-08-05).
#
#    config.TARGET_LATITUDE_DEG / TARGET_LONGITUDE_DEG elle yazılmış iki
#    sayıydı ve pedin 49.9 m GÜNEYBATISINI gösteriyordu. QR pedi 2 m x 2 m,
#    yani hata kenar uzunluğunun 25 KATIYDI: uçak boş çimene
#    daldı.
#
#    NEDENİ - İKİ FARKLI "HOME" ORİJİNİ:
#      1) PX4'ün belgelenmiş varsayılanı     47.397742 / 8.545594
#      2) gz dünyasının kendi <spherical_coordinates> etiketi
#         47.397971 / 8.546164     <- gz altında geçerli olan budur
#    Aralarında 49.9 m var. Hedef (1)'e 500 m eklenerek türetilmişti.
#
#    Bu hata sınıfı SESSİZDİR: kod çalışır, uçak uçar, dalar - yalnızca
#    yanlış yere. Hiçbir birim testi yakalamaz, çünkü iki sayı da tamamen
#    geçerli koordinatlardır. Bu yüzden bu test sayıları DÜNYA DOSYASINDAN
#    YENİDEN TÜRETİR ve config ile karşılaştırır. Dünya kayarsa test
#    başarısız olur.

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from utils.geo_utils import offset_lat_lon, distance_m, bearing_deg

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "sim", "worlds", "qr_target.sdf")

# Ne kadar sapmaya izin var? QR pedi 2 m x 2 m. Uçağın QR'ı hedef alana
# koyabilmesi için nişan noktası pedin üzerinde olmalı; 1 m pedin yarısıdır
# - çok cömert, ama "50 m yanlış" türündeki hatayı kesin olarak
# yakalar.
TOLERANCE_M = 1.0

PASS = []


def check(label, cond, detail=""):
    # ⚠️ `assert` sonradan eklendi: bu yardımcı eskiden pytest'i başarısız
    #    KILMIYORDU, yani tek tek kontroller FAIL basarken takım yeşil kalıyordu.
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def world_origin():
    """gz dünyasının <spherical_coordinates> etiketinden gelen orijin."""
    sc = ET.parse(WORLD).getroot().find("world/spherical_coordinates")
    assert sc is not None, "no <spherical_coordinates> in the world"
    return (float(sc.find("latitude_deg").text),
            float(sc.find("longitude_deg").text))


def qr_pad_position():
    """qr_pad include'unun <pose>'undan: metre cinsinden (x=doğu, y=kuzey)."""
    for inc in ET.parse(WORLD).getroot().iter("include"):
        name = inc.find("name")
        if name is not None and name.text == "qr_pad":
            p = inc.find("pose").text.split()
            return float(p[0]), float(p[1])
    raise AssertionError("no qr_pad include in the world")


def test_world_file_is_readable():
    print("\n1) THE WORLD FILE CAN BE READ")
    lat, lon = world_origin()
    check("world origin found", True, "%.9f / %.9f" % (lat, lon))
    east, north = qr_pad_position()
    check("qr_pad pose found", True, "east=%.1f m north=%.1f m" % (east, north))

    # ⚠️ Hatanın tam kaynağı bu. Dünyanın orijini PX4'ün belgelenmiş
    #    varsayılanıyla AYNI DEĞİL; bu testin var olma nedeni bu.
    px4_lat, px4_lon = 47.397742, 8.545594
    gap = distance_m(lat, lon, px4_lat, px4_lon)
    check("world origin != PX4 default (the source of the bug)",
          gap > 10.0, "%.1f m apart" % gap)


def test_config_target_is_on_the_pad():
    print("\n2) IS THE CONFIG TARGET ACTUALLY ON THE PAD")
    o_lat, o_lon = world_origin()
    east, north = qr_pad_position()

    exp_lat, exp_lon = offset_lat_lon(o_lat, o_lon, north_m=north, east_m=east)
    deviation = distance_m(exp_lat, exp_lon,
                           config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)

    check("target derived from the world", True, "%.7f / %.7f" % (exp_lat, exp_lon))
    check("target held in config", True, "%.7f / %.7f" % (
        config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG))
    check("deviation <= %.1f m" % TOLERANCE_M, deviation <= TOLERANCE_M,
          "deviation = %.2f m" % deviation)
    assert deviation <= TOLERANCE_M, (
        "the config target is %.1f m off the pad. World origin %.9f/%.9f, "
        "qr_pad at (%.1f east, %.1f north) -> the target should be %.7f/%.7f."
        % (deviation, o_lat, o_lon, east, north, exp_lat, exp_lon))


def test_distance_and_bearing():
    print("\n3) DISTANCE AND BEARING FROM THE ORIGIN TO THE TARGET")
    o_lat, o_lon = world_origin()
    east, north = qr_pad_position()

    d = distance_m(o_lat, o_lon,
                   config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)
    b = bearing_deg(o_lat, o_lon,
                    config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)

    exp_d = (east ** 2 + north ** 2) ** 0.5
    check("distance matches the pose", abs(d - exp_d) <= TOLERANCE_M,
          "%.1f m (expected %.1f)" % (d, exp_d))
    # qr_pad (500, 0)'da -> tam doğu -> 90 derece
    if north == 0.0 and east > 0:
        check("bearing is due east (90 degrees)", abs(b - 90.0) <= 0.5,
              "%.2f degrees" % b)


def test_approach_chain_is_consistent():
    print("\n4) IS THE TARGET CONSISTENT WITH THE APPROACH GEOMETRY")
    # Hayalet waypoint hedefin APPROACH_GHOST_DISTANCE_M arkasına yerleştirilir.
    # Hedef kalkış noktasına çok yakınsa uçak dönüşü bitiremeden hedefi
    # geçer. Eski hatanın teşhis edildiği İLK belirti
    # buydu.
    o_lat, o_lon = world_origin()
    d = distance_m(o_lat, o_lon,
                   config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)
    check("target is far enough out for the ghost waypoint",
          d > config.APPROACH_GHOST_DISTANCE_M * 0.5,
          "target at %.0f m, ghost distance %.0f m" % (
              d, config.APPROACH_GHOST_DISTANCE_M))


if __name__ == "__main__":
    test_world_file_is_readable()
    test_config_target_is_on_the_pad()
    test_distance_and_bearing()
    test_approach_chain_is_consistent()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
