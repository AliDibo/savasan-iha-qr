# tests/test_gps_guidance.py - dalış sırasında GPS tabanlı yanal yönlendirme
#
#     python3 tests/test_gps_guidance.py
#
# ⚠️ BU TEST GERÇEK BİR HATADAN SONRA YAZILDI (2026-08-05).
#    Dalış SABİT bir duruş koruyordu (roll=0) ve hedefi 42.5 m ISKALADI.
#    QR pedi 2x2 m, yani ıskalama kenar uzunluğunun 21 katıydı -> ped
#    kareye hiç girmedi -> 4879 karede 0 QR tespiti. Görsel ortalama da
#    devreye giremedi, çünkü önce QR'ı GÖRMESİ gerekiyor
#    (tavuk-yumurta).
#
#    BU İŞTE İŞARET HATASI ÖLÜMCÜLDÜR: yanlış yöne yatıran bir düzeltme
#    sapmayı kapatmak yerine BÜYÜTÜR ve bunu ancak uçarak öğrenirsiniz.
#    Bu yüzden yön burada, uçuştan önce kilitleniyor.

from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from states.dive_state import DiveState
from utils.geo_utils import offset_lat_lon, distance_m

PASS = []


def check(label, cond, detail=""):
    # ⚠️ `assert` sonradan eklendi: bu yardımcı eskiden pytest'i başarısız
    #    KILMIYORDU, yani tek tek kontroller FAIL basarken takım yeşil kalıyordu.
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


class FakeTelemetry:
    """Telemetrinin yerine geçebilecek en küçük nesne."""
    def __init__(self, lat, lon, heading):
        self.latitude_deg = lat
        self.longitude_deg = lon
        self.heading_deg = heading
        self.rel_alt_m = 100.0


def position(north_m, east_m):
    """Hedeften verilen miktar kadar kaydırılmış bir konum."""
    return offset_lat_lon(config.TARGET_LATITUDE_DEG,
                          config.TARGET_LONGITUDE_DEG,
                          north_m, east_m)


def test_sign_convention():
    print("\n1) SIGN CONVENTION - does the correction bank the RIGHT way")
    d = DiveState()

    # Uçak hedefin 200 m BATISINDA, burun tam DOĞUYA (90 derece) bakıyor.
    # Hedef tam önde -> kerteriz hatası ~0 -> roll ~0 olmalı.
    lat, lon = position(0, -200)
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 90.0))
    check("target dead ahead -> roll ~ 0", abs(roll) < 1.0,
          "roll=%+.2f error=%+.2f distance=%.0f" % (roll, error, distance))

    # Aynı yer, ama burun KUZEYE (0 derece) bakıyor. Hedef DOĞUDA, yani
    # SAĞDA -> sağa yatış -> POZİTİF roll.
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 0.0))
    check("target to the RIGHT -> POSITIVE roll", roll > 0,
          "roll=%+.2f error=%+.2f" % (roll, error))

    # Burun GÜNEYE (180 derece) bakıyor. Hedef SOLDA -> negatif.
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 180.0))
    check("target to the LEFT -> negative roll", roll < 0,
          "roll=%+.2f error=%+.2f" % (roll, error))


def test_clamping():
    print("\n2) CLAMPING - the dive is the riskiest phase, do not forget it")
    d = DiveState()
    lat, lon = position(0, -200)
    # Burun tam olarak hedeften UZAĞA bakıyor (270 = batı) -> hata 180
    # dereceye yakın.
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 270.0))
    check("roll is clamped on an extreme error",
          abs(roll) <= config.QRDIVE_GPS_MAX_ROLL_DEG + 1e-6,
          "roll=%+.1f limit=%.1f (raw error %+.1f)" % (
              roll, config.QRDIVE_GPS_MAX_ROLL_DEG, error))


def test_correction_freezes_when_close():
    print("\n3) THE CORRECTION FREEZES CLOSE TO THE TARGET")
    # ⚠️ Birkaç metre içinde küçük bir konum hatası kerterizi 180 derece
    #    savurabilir; ona göre düzeltmek uçağı son anda sert yatışa
    #    sokar.
    d = DiveState()
    lat, lon = position(0, -5)     # hedeften 5 m
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 90.0))
    check("no roll produced when very close", roll is None,
          "distance=%.1f m, threshold=%.1f m" % (
              distance, config.QRDIVE_GPS_MIN_DISTANCE_M))

    # Eşiğin hemen ötesinde yeniden çalışmalı (yanlış-pozitif koruması).
    lat, lon = position(0, -(config.QRDIVE_GPS_MIN_DISTANCE_M + 20))
    roll, error, distance = d._gps_roll(FakeTelemetry(lat, lon, 0.0))
    check("works again beyond the threshold", roll is not None,
          "distance=%.1f m roll=%+.2f" % (distance, roll if roll else 0))


def test_can_be_disabled():
    print("\n4) THE FEATURE CAN BE TURNED OFF (falls back to a blind dive)")
    d = DiveState()
    lat, lon = position(0, -200)
    previous = config.QRDIVE_GPS_GUIDANCE
    try:
        config.QRDIVE_GPS_GUIDANCE = False
        roll, _, _ = d._gps_roll(FakeTelemetry(lat, lon, 0.0))
        check("no roll produced while disabled", roll is None, "roll=%s" % roll)
    finally:
        config.QRDIVE_GPS_GUIDANCE = previous


def test_missing_telemetry():
    print("\n5) 0/0 IS NOT SILENTLY TREATED AS A POSITION")
    # ⚠️ lat=lon=0 "Gine Körfezi" demek değildir, "veri yok" demektir.
    #    Ondan kerteriz hesaplamak uçağı Afrika'ya yönlendirirdi.
    d = DiveState()
    roll, _, _ = d._gps_roll(FakeTelemetry(0.0, 0.0, 0.0))
    check("no roll produced on empty telemetry", roll is None, "roll=%s" % roll)


def test_continue_threshold_is_consistent():
    print("\n7) THE POST-QR CONTINUE THRESHOLD")
    # ⚠️ Devam eşiği tabanın ÜSTÜNDE olmalı. Altında olsaydı önce taban
    #    tetiklenir ve devam ayarı HİÇBİR ŞEY YAPMAZDI - hem de sessizce: kod
    #    çalışır, hata fırlatmaz ve her zaman yalnızca bir kare
    #    toplar.
    continue_alt = config.QRDIVE_QR_CONTINUE_ALTITUDE_M
    floor = config.DIVE_PULL_UP_ALTITUDE_M
    check("continue threshold > pull-up floor", continue_alt > floor,
          "continue=%.1f > floor=%.1f" % (continue_alt, floor))

    # Devam eşiği uçuşta ölçülen ilk tespit irtifasının ALTINDA olmalı,
    # yoksa devam edilecek bir şey yoktur.
    # ⚠️ Bu QR_FIRST_DETECT_ALTITUDE_M'yi (41.7, uçuştaki EN KÖTÜ gözlem)
    #    kullanır, QR_DECODE_ALTITUDE_M'yi (40, sabit kamera testi) DEĞİL.
    #    Bu kontrolün ilk sürümü 40 kullandı ve test başarısız oldu - ki doğru
    #    sonuç buydu: iki farklı ölçümü aynı şey gibi ele almak tam olarak bu
    #    projenin tekrarlayan hatası.
    check("continue threshold < in-flight first-detection altitude",
          continue_alt < config.QR_FIRST_DETECT_ALTITUDE_M,
          "continue=%.1f < first_detect=%.1f" % (
              continue_alt, config.QR_FIRST_DETECT_ALTITUDE_M))

    # Kazanılan kare: (ilk_tespit - devam_eşiği) / alçalma_hızı
    DESCENT_M_S = 32.0      # ölçüldü
    # ⚠️ BU ESKİDEN 30.0 DİYORDU VE HİÇ ÖLÇÜLMEMİŞTİ. Kaydedilen 5 uçuşun kare
    #    raporlarından sayıldı (2026-08-06): kamera zinciri saniyede
    #    22.34 / 22.37 / 22.41 / 22.48 / 22.76 kare veriyor.
    #    30 varsaymak burada türetilen her kare sayısını üçte bir şişiriyordu.
    FPS = 22.3
    window_s = (config.QR_FIRST_DETECT_ALTITUDE_M - continue_alt) / DESCENT_M_S
    frames = window_s * FPS
    # ⚠️ BUNUN DOĞRULADIĞI SAYI DÜŞTÜ, AMA TASARIM KÖTÜLEŞTİĞİ İÇİN
    #    DEĞİL. Eskiden FPS=30 ve 41.7 m'lik bir ilk tespit irtifasıyla "en az 5
    #    kare" iddia ediyordu. İki girdi de yanlıştı: ölçülen hız 22.3 ve şimdi
    #    gözlenen en kötü ilk tespit 38.1 m. Dürüst girdilerle aynı aritmetik
    #    ~2 verir.
    #
    #    Bu model bilerek kötümser - yalnızca ilk tespit ile devam eşiği
    #    arasındaki kareleri sayar, oysa uçak gerçekte eşiğin biraz ötesine
    #    kadar alçalmaya devam eder. Kaydedilen 5 uçuş 5 / 7 / 10 / 10 / 10
    #    geçerli kare topladı, yani model kabaca iki kat eksik tahmin
    #    ediyor.
    #
    #    Korunan şey payın işaretidir: şart TEK geçerli karedir ve devam etmek
    #    bundan fazlasını kazandırmalıdır.
    check("continuing buys more than the single required frame", frames >= 2.0,
          "%.2f s -> ~%.1f frames modelled (worst observation %.1f m); "
          "5 recorded flights collected 5/7/10/10/10" % (
              window_s, frames, config.QR_FIRST_DETECT_ALTITUDE_M))

    # ⚠️ Şartname (s.20) dalış bitişinin +-1 saniyesi içinde doğrular. İlk
    #    tespit ile dalış bitişi arasındaki boşluk buna SIĞMALIDIR.
    check("first detection is inside the +-1 s window around the dive end",
          window_s <= 1.0, "%.2f s apart (limit 1.00)" % window_s)

    # Ölçülen irtifa kaybından en alçak noktayı tahmin et.
    WORST_LOSS = 16.46
    lowest = continue_alt - WORST_LOSS
    check("estimated lowest point > 15 m", lowest > 15.0,
          "%.1f - %.1f = %.1f m" % (continue_alt, WORST_LOSS, lowest))


def test_pull_up_floor_was_raised():
    print("\n6) THE PULL-UP FLOOR WAS RAISED BY MEASUREMENT")
    # Ölçülen EN KÖTÜ irtifa kaybı 16.46 m idi (5 uçuşta).
    WORST_LOSS = 16.46
    margin = config.DIVE_PULL_UP_ALTITUDE_M - WORST_LOSS
    check("the floor exceeds the worst measured loss",
          config.DIVE_PULL_UP_ALTITUDE_M > WORST_LOSS,
          "floor=%.1f m, loss=%.1f m -> margin=%.1f m" % (
              config.DIVE_PULL_UP_ALTITUDE_M, WORST_LOSS, margin))
    check("margin of at least 10 m", margin >= 10.0, "margin=%.1f m" % margin)
    # Taban okuma eşiğinin ALTINDA kalmalı, yoksa QR hiç görülmez.
    check("floor is below the 40 m decode threshold",
          config.DIVE_PULL_UP_ALTITUDE_M < 40.0,
          "floor=%.1f m < 40 m" % config.DIVE_PULL_UP_ALTITUDE_M)


if __name__ == "__main__":
    test_sign_convention()
    test_clamping()
    test_correction_freezes_when_close()
    test_can_be_disabled()
    test_missing_telemetry()
    test_continue_threshold_is_consistent()
    test_pull_up_floor_was_raised()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
