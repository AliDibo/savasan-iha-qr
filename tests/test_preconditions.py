# tests/test_preconditions.py - dört ön koşul için gerileme testleri. Araç
# ya da otopilot GEREKMEZ.
#
#     python3 tests/test_preconditions.py
#
# Bunlar "QR'a dal" işinin ÖN KOŞULLARIDIR. Dördü de orijinal kodda
# eksikti ve dördü de SESSİZDİ - kod çalışıyormuş gibi
# görünüyordu:
#
#   P1  perception_result_queue hiç okunmuyordu -> QR verisi göreve hiç
#       ulaşmıyordu (ve kuyruk sınırsız büyüyordu)
#   P2  goto_location AMSL bekliyor, config göreli irtifa veriyordu ->
#       dalış deniz seviyesinde olmayan her sahada abort ediyordu
#   P3  65 derecelik dalış ile 105 m'lik tetik mesafesi tutarsızdı ->
#       QR hedef alana hiç girmiyordu
#   P4  dive_state tamamen kördü -> kamerayı hiç kullanmıyordu

from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from utils.geo_utils import offset_lat_lon as _offset_ll

PASS = []


def check(label, cond, detail=""):
    # ⚠️ `assert` SONRADAN EKLENDİ (2026-08-05). Bu yardımcı eskiden yalnızca
    #    listeye ekleyip yazdırıyordu; pytest'i başarısız KILMIYORDU.
    #    Sonuç: bir kontrol ekranda FAIL basarken pytest yine "passed"
    #    bildirebiliyordu. Gerçekten oldu - GPS yönlendirme eklendiğinde iki
    #    kontrol sessizce bozuldu ve test takımı yeşil kaldı.
    #    Tam olarak bu projenin tekrarlayan hata modu: kod çalışıyor, kimse
    #    bağırmıyor ve cevap yanlış.
    PASS.append(bool(cond))
    print("  %-50s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def run(coro):
    import asyncio
    return asyncio.get_event_loop().run_until_complete(coro)


class StubQ:
    def __init__(self, items=None):
        self.items = list(items or [])

    def put_nowait(self, x):
        self.items.append(x)

    def get_nowait(self):
        if not self.items:
            raise Exception("empty")
        return self.items.pop(0)


# ======================================================================
# P1 - algılama -> görev bağlantısı
# ======================================================================
def test_p1():
    print("=" * 76)
    print("  P1 - is perception_result_queue wired into the mission")
    print("=" * 76)

    from processes.mission_controller import MissionController

    q = StubQ([
        {"type": "qr", "data": "old", "in_av": False, "error": [0.9, 0.9]},
        {"type": "yolo", "data": [{"label": "plane"}]},
        {"type": "qr", "data": "new", "in_av": True, "error": [0.1, 0.1]},
    ])
    mc = MissionController(
        vehicle=None, telemetry=None,
        comm_command_queue=StubQ(), comm_status_queue=StubQ(),
        perception_command_queue=StubQ(), perception_result_queue=q,
    )

    check("qr_result empty at construction", mc.qr_result is None)
    mc._drain_perception()

    check("queue drained COMPLETELY (no unbounded growth)",
          len(q.items) == 0, "%d left" % len(q.items))
    check("qr_result populated", mc.qr_result is not None)
    check("the LATEST QR was kept (not the old one)",
          mc.qr_result and mc.qr_result.get("data") == "new",
          str(mc.qr_result and mc.qr_result.get("data")))
    check("arrival time stamped (required for staleness)",
          mc.qr_result and "t" in mc.qr_result)
    check("yolo detections were taken too", mc.detections is not None)
    print()


# ======================================================================
# P2 - irtifa referansı
# ======================================================================
class _Tel:
    def __init__(self, abs_alt, rel_alt, updated=True):
        self.abs_alt_m = abs_alt
        self.rel_alt_m = rel_alt
        self.last_update_time = 1.0 if updated else 0.0


class _Store:
    def __init__(self, tel):
        self._t = tel

    def get(self):
        return self._t


def _make_vehicle(store):
    from vehicle import Vehicle
    v = Vehicle.__new__(Vehicle)          # MAVSDK System() oluşturmadan
    v._telemetry_store = store
    v._offboard_active = False
    v.sent = []

    async def fake_goto(lat, lon, abs_alt_m, yaw_deg=0.0):
        v.sent.append(abs_alt_m)

    v.goto_location = fake_goto
    return v


def test_p2():
    print("=" * 76)
    print("  P2 - goto_location expects AMSL, config supplies relative")
    print("=" * 76)

    from vehicle import VehicleCommandError

    # PX4 SITL varsayılanı: 488 m'deki Zürih
    v = _make_vehicle(_Store(_Tel(abs_alt=520.0, rel_alt=32.0)))
    check("field elevation recovered", abs(v.field_elevation_m() - 488.0) < 1e-6,
          "%.1f m AMSL" % v.field_elevation_m())

    run(v.goto_location_rel(41.0, 36.0, config.APPROACH_SAFE_ALTITUDE_M))
    expected = 488.0 + config.APPROACH_SAFE_ALTITUDE_M
    check("relative %.0f m -> absolute %.0f m" % (config.APPROACH_SAFE_ALTITUDE_M, expected),
          abs(v.sent[-1] - expected) < 1e-6, "commanded: %.1f" % v.sent[-1])
    check("THE OLD BUG: raw 100 is not sent (388 m below ground)",
          abs(v.sent[-1] - config.APPROACH_SAFE_ALTITUDE_M) > 1.0)

    v2 = _make_vehicle(_Store(_Tel(0.0, 0.0, updated=False)))
    try:
        run(v2.goto_location_rel(41.0, 36.0, 100.0))
        raised = False
    except VehicleCommandError:
        raised = True
    check("raises when there is no telemetry (does not assume 0)", raised)

    # --- GERÇEK GERİLEME: saha yüksekliği dalış kapısını kapatıyor mu? ---
    #
    # Test sihirli bir sayıya bağlı OLMAMALI: eski kodu bozacak saha yüksekliği
    # config değerlerinden türetilir. Yaklaşma irtifası ile dalış eşiği
    # arasındaki paydan büyük herhangi bir yükseklik eski kodu ABORT'a
    # düşürürdü.
    margin = config.APPROACH_SAFE_ALTITUDE_M - config.DIVE_MIN_ENTRY_ALTITUDE_M
    critical_elevation = margin + 10.0        # payı aşan ilk yükseklik

    check("NEW code: the gate stays OPEN at any field elevation",
          config.APPROACH_SAFE_ALTITUDE_M >= config.DIVE_MIN_ENTRY_ALTITUDE_M,
          "relative command -> rel=%.0f >= threshold=%.0f"
          % (config.APPROACH_SAFE_ALTITUDE_M, config.DIVE_MIN_ENTRY_ALTITUDE_M))

    check("OLD code: would ABORT at a site %.0f m up" % critical_elevation,
          (config.APPROACH_SAFE_ALTITUDE_M - critical_elevation) < config.DIVE_MIN_ENTRY_ALTITUDE_M,
          "AMSL command -> rel=%.0f < threshold=%.0f"
          % (config.APPROACH_SAFE_ALTITUDE_M - critical_elevation,
             config.DIVE_MIN_ENTRY_ALTITUDE_M))

    # Zürih (PX4 SITL varsayılanı) onu doğrudan bozardı.
    check("OLD code: at Zurich (488 m) it commanded below ground",
          (config.APPROACH_SAFE_ALTITUDE_M - 488.0) < 0,
          "rel=%.0f m" % (config.APPROACH_SAFE_ALTITUDE_M - 488.0))

    # İrtifa zincirinin tutarlılığı
    check("altitude chain consistent (takeoff >= approach > dive threshold)",
          config.TAKEOFF_ALTITUDE_M >= config.APPROACH_SAFE_ALTITUDE_M
          > config.DIVE_MIN_ENTRY_ALTITUDE_M,
          "%.0f >= %.0f > %.0f" % (config.TAKEOFF_ALTITUDE_M,
                                   config.APPROACH_SAFE_ALTITUDE_M,
                                   config.DIVE_MIN_ENTRY_ALTITUDE_M))
    print()


# ======================================================================
# P3 - dalış geometrisi
# ======================================================================
def test_p3():
    print("=" * 76)
    print("  P3 - dive geometry: does the target stay IN FRAME for the whole dive")
    print("=" * 76)

    # ⚠️ BU TESTİN ARKASINDAKİ İLKE DEĞİŞTİ (2026-08-05, ölçümle).
    #
    #    ESKİ İLKE: "dalış açısı girişteki görüş hattı açısına eşit olmalı,
    #    böylece QR baştan sona optik eksende sabit kalır."
    #    Uçak tam olarak pitch yönünde uçsaydı bu doğru olurdu. UÇMUYOR:
    #    anlık yol açısı ~50 dereceye ulaşıyor, ama ORTALAMA 45, çünkü dalışın
    #    başında burun henüz aşağı inmemiştir ve uçak çok yer
    #    kat eder.
    #
    #    SONUCU ÖLÇÜLDÜ: eski tetikle (84 m) uçak 40 m irtifaya 3.9 m kalmışken
    #    vardı; o irtifada kamera yeri 17.2 m ile 54.0 m önde görür, yani hedef
    #    karenin ALTINDA kaldı. 4879 kare, sıfır QR
    #    tespiti.
    #
    #    YENİ İLKE: hedef OKUMA İRTİFASINDA optik eksende olmalı ve dalış
    #    boyunca dikey görüş alanından asla çıkmamalı. Aşağıdakiler bunu
    #    test eder.
    los_entry = math.degrees(math.atan2(config.APPROACH_SAFE_ALTITUDE_M,
                                        config.APPROACH_DIVE_ARM_DISTANCE_M))
    check("at entry the target is ABOVE the boresight (LOS < pitch)",
          los_entry < abs(config.DIVE_PITCH_DEG),
          "LOS=%.1f < pitch=%.1f" % (los_entry, abs(config.DIVE_PITCH_DEG)))

    # Okuma irtifasında görüş hattı pitch'e tam olarak eşit olmalı (optik eksen).
    remaining_at_decode = (config.APPROACH_DIVE_ARM_DISTANCE_M
                           - (config.APPROACH_SAFE_ALTITUDE_M - config.QR_DECODE_ALTITUDE_M)
                           / math.tan(math.radians(config.DIVE_EFFECTIVE_PATH_ANGLE_DEG)))
    los_decode = math.degrees(math.atan2(config.QR_DECODE_ALTITUDE_M, remaining_at_decode))
    check("at decode altitude the target is ON the BORESIGHT (+-2)",
          abs(los_decode - abs(config.DIVE_PITCH_DEG)) <= 2.0,
          "LOS=%.1f pitch=%.1f (target %.1f m ahead)" % (
              los_decode, abs(config.DIVE_PITCH_DEG), remaining_at_decode))

    # Dalış boyunca dikey görüş alanından çıkmamalı.
    # VFOV kamera modelinden okunur - elle yazılmış bir sayı değildir.
    sys.path.insert(0, os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim", "tools"))
    import cam_params
    vfov = math.degrees(cam_params.vfov_rad())
    top_edge = abs(config.DIVE_PITCH_DEG) - vfov / 2
    bottom_edge = abs(config.DIVE_PITCH_DEG) + vfov / 2

    outside = []
    for h in (120, 100, 80, 60, 50, 40, 35, config.DIVE_PULL_UP_ALTITUDE_M):
        ground = (config.APPROACH_DIVE_ARM_DISTANCE_M
                  - (config.APPROACH_SAFE_ALTITUDE_M - h)
                  / math.tan(math.radians(config.DIVE_EFFECTIVE_PATH_ANGLE_DEG)))
        if ground <= 0.5:
            outside.append((h, "underneath the aircraft"))
            continue
        los = math.degrees(math.atan2(h, ground))
        if not (top_edge <= los <= bottom_edge):
            outside.append((h, "LOS=%.1f" % los))
    check("target in frame CONTINUOUSLY from entry to the pull-up floor",
          not outside,
          "camera sees %.1f-%.1f degrees; outside: %s" % (
              top_edge, bottom_edge, outside or "none"))

    check("above the QR plate threshold (>=45, rulebook p.17)",
          abs(config.DIVE_PITCH_DEG) >= config.QR_PLATE_MIN_LOOKDOWN_DEG,
          "%.1f >= %.0f" % (abs(config.DIVE_PITCH_DEG),
                            config.QR_PLATE_MIN_LOOKDOWN_DEG))
    check("dive entry altitude >= 100 m (rulebook p.18)",
          config.DIVE_MIN_ENTRY_ALTITUDE_M >= 100.0,
          "%.0f m" % config.DIVE_MIN_ENTRY_ALTITUDE_M)

    old_los = math.degrees(math.atan2(100.0, 105.0))
    check("the OLD values (65/105) are caught as inconsistent",
          abs(old_los - 65.0) > 2.0,
          "line of sight=%.1f vs dive=65.0 -> difference %.1f" % (old_los, abs(old_los - 65.0)))
    print()


# ======================================================================
# P4 - görsel ortalama
# ======================================================================
class _NullLive:
    def start(self): pass
    def stop(self): pass
    def update(self, *a): pass


class _FakeTelD:
    rel_alt_m = 60.0
    pitch_deg = -55.0
    vel_north_m_s = 20.0
    vel_east_m_s = 0.0
    vel_down_m_s = 25.0

    # ⚠️ KONUM ALANLARI SONRADAN EKLENDİ (2026-08-05).
    #    Dalışa GPS yanal yönlendirme eklendiğinde _gps_roll bu alanları
    #    okumaya başladı. Sahte nesnede bunlar olmadan test AttributeError ile
    #    başarısız oluyordu - ki bu DOĞRU davranıştı: eksik bir alan uçuşta da
    #    dalışı çökertirdi. Kod savunmacı hale getirildi (getattr), AMA sahteyi
    #    eksik bırakmak testi anlamsızlaştırırdı: "dalış doğru olduğu için"
    #    değil "alan olmadığı için" geçerdi. Bu yüzden sahte GERÇEKÇİ yapıldı:
    #    hedefin 200 m batısında, burun tam ona dönük. Kerteriz hatası bu
    #    durumda ~0'dır ve GPS düzeltmesi de
    #    öyle.
    latitude_deg, longitude_deg = _offset_ll(
        config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG, 0.0, -200.0)
    heading_deg = 90.0     # tam doğu, yani hedefe doğru


class _FakeVeh:
    def __init__(self):
        self.last = None

    async def set_attitude(self, roll_deg, pitch_deg, yaw_rate_deg_s, thrust):
        self.last = (roll_deg, pitch_deg, thrust)


class _FakeMission:
    def __init__(self):
        self.telemetry = type("S", (), {"get": staticmethod(lambda: _FakeTelD())})()
        self.vehicle = _FakeVeh()
        self.qr_result = None
        self.qr_dive_report = None
        self.changed = None

    async def _change_state(self, s):
        self.changed = s.name


def _new_dive():
    from states.dive_state import DiveState
    d = DiveState()
    d._entry_time = time.monotonic() - 1.0
    d._entry_wall = time.time() - 1.0
    d._entry_alt_m = 120.0
    d._live = _NullLive()
    return d


def _qr(ex=0.0, ey=0.0, in_av=True, age=0.0, data="TEKNOFEST"):
    return {"data": data, "error": [ex, ey], "box": [900, 500, 120, 120],
            "in_av": in_av, "t": time.monotonic() - age}


def test_p4():
    print("=" * 76)
    print("  P4 - visual QR centering during the dive")
    print("=" * 76)

    previous_pullup = config.QRDIVE_PULLUP_ON_QR
    config.QRDIVE_PULLUP_ON_QR = False   # önce ortalamayı tek başına ölç

    # ⚠️ BU KONTROLÜN ANLAMI DEĞİŞTİ (2026-08-05).
    #    Eskiden "QR yok -> roll 0'da SABİT" bekliyordu. Ama bu davranış
    #    dalışın hedefi 42.5 m ıskalamasına yol açtı (ölçüldü). Artık QR yokken
    #    GPS yanal yönlendirme çalışıyor. Sahte telemetri TAM OLARAK hedefe
    #    yönelik, bu yüzden kerteriz hatası ~0 ve düzeltme de ~0 - ama bu kez
    #    anlamı "hesaplandı ve sıfır çıktı", "hiç
    #    hesaplanmadı" değil.
    # Bu kontrol YANAL yönlendirmeyi ölçer. GPS dikey yönlendirmesi (2026-12-04)
    # sahte telemetrinin burun açısına göre pitch'i değiştirir; burada kapalı.
    prev_gps_pitch = config.QRDIVE_GPS_PITCH_GUIDANCE
    config.QRDIVE_GPS_PITCH_GUIDANCE = False
    m = _FakeMission(); d = _new_dive(); run(d.update(m))
    config.QRDIVE_GPS_PITCH_GUIDANCE = prev_gps_pitch
    check("no QR, ALIGNED with the target -> correction ~0",
          abs(m.vehicle.last[0]) < 1.0
          and abs(m.vehicle.last[1] - config.DIVE_PITCH_DEG) < 1e-9,
          "roll=%+.1f pitch=%+.1f" % m.vehicle.last[:2])

    # QR yok ama hedef SAĞDA -> GPS yönlendirme sağa yatırmalı.
    # 42.5 m'lik ıskalamayı kapatan mekanizma tam olarak budur.
    m = _FakeMission()
    _FakeTelD.heading_deg = 0.0            # burun kuzeyde, yani hedef doğuda
    d = _new_dive(); run(d.update(m))
    check("no QR, target to the RIGHT -> GPS banks right",
          m.vehicle.last[0] > 1.0, "roll=%+.1f" % m.vehicle.last[0])
    _FakeTelD.heading_deg = 90.0           # geri yükle

    m = _FakeMission(); m.qr_result = _qr(ex=+0.5); d = _new_dive(); run(d.update(m))
    check("QR to the RIGHT -> POSITIVE roll (bank right)", m.vehicle.last[0] > 0,
          "roll=%+.1f" % m.vehicle.last[0])

    m = _FakeMission(); m.qr_result = _qr(ex=-0.5); d = _new_dive(); run(d.update(m))
    check("QR to the LEFT -> negative roll", m.vehicle.last[0] < 0,
          "roll=%+.1f" % m.vehicle.last[0])

    # QR aşağıda: burun daha aşağı isterdi ama DIVE_MAX_NOSE_DOWN_DEG sınırı
    # var; temel açı sınırdaysa komut sınırda kalır, asla ötesine geçmez.
    m = _FakeMission(); m.qr_result = _qr(ey=+0.5); d = _new_dive(); run(d.update(m))
    check("QR BELOW -> pitch not shallower, never past the nose-down limit",
          -config.DIVE_MAX_NOSE_DOWN_DEG - 1e-9 <= m.vehicle.last[1]
          <= config.DIVE_PITCH_DEG + 1e-9,
          "pitch=%+.1f (base %+.1f)" % (m.vehicle.last[1], config.DIVE_PITCH_DEG))
    m = _FakeMission(); m.qr_result = _qr(ey=-0.5); d = _new_dive(); run(d.update(m))
    check("QR ABOVE -> pitch LESS negative",
          m.vehicle.last[1] > config.DIVE_PITCH_DEG,
          "pitch=%+.1f (base %+.1f)" % (m.vehicle.last[1], config.DIVE_PITCH_DEG))

    m = _FakeMission(); m.qr_result = _qr(ex=1.0); d = _new_dive(); run(d.update(m))
    check("roll is clamped (+-%.0f)" % config.QRDIVE_QR_MAX_ROLL_DEG,
          abs(m.vehicle.last[0]) <= config.QRDIVE_QR_MAX_ROLL_DEG + 1e-9,
          "roll=%+.1f" % m.vehicle.last[0])

    m = _FakeMission(); m.qr_result = _qr(ey=1.0); d = _new_dive(); run(d.update(m))
    deviation = abs(m.vehicle.last[1] - config.DIVE_PITCH_DEG)
    check("pitch deviation is clamped (+-%.0f)" % config.QRDIVE_QR_MAX_PITCH_DELTA_DEG,
          deviation <= config.QRDIVE_QR_MAX_PITCH_DELTA_DEG + 1e-9,
          "deviation=%.1f" % deviation)

    # --- EMNİYET FİLTRELERİ ---
    m = _FakeMission()
    m.qr_result = _qr(ex=0.9, age=config.QRDIVE_QR_MAX_AGE_S + 0.3)
    d = _new_dive(); run(d.update(m))
    # ⚠️ TOLERANS GEVŞETİLDİ (2026-08-05). Bu kontrolün anlamı "roll sıfır
    #    olmalı" değil, "ortalama için BAYAT bir QR kullanılmamalı"dır.
    #    QR yokken roll eskiden tam 0'dı; artık GPS yönlendirme çalışıyor ve
    #    sahte telemetri hedefe yönelik olduğu için roll ~0 ama TAM 0 değil:
    #    offset_lat_lon düz-Dünya yaklaşımı, bearing_deg ise küresel bir
    #    yaklaşım kullanıyor ve aradaki küçük fark mikroskobik bir roll
    #    üretiyor. İki durumu ayıran şey: ex=0.9'luk bir QR ortalaması yaklaşık
    #    10.8 derece verirdi. 1 derecenin altında kalmak QR'ın kullanılmadığı
    #    anlamına gelir.
    check("a STALE QR is ignored -> centering NOT applied",
          abs(m.vehicle.last[0]) < 1.0,
          "roll=%+.3f (it would be ~%.1f if the QR were used)" % (
              m.vehicle.last[0], 0.9 * config.QRDIVE_QR_ROLL_GAIN))

    m = _FakeMission(); d = _new_dive()
    m.qr_result = _qr(ex=0.9)
    m.qr_result["t"] = d._entry_time - 0.1      # dalış başlamadan ÖNCE okundu
    run(d.update(m))
    check("a QR read BEFORE the dive is ignored",
          abs(m.vehicle.last[0]) < 1.0,
          "roll=%+.3f (it would be ~%.1f if the QR were used)" % (
              m.vehicle.last[0], 0.9 * config.QRDIVE_QR_ROLL_GAIN))

    # --- ŞARTNAME: in_av koşulu ---
    config.QRDIVE_PULLUP_ON_QR = True

    m = _FakeMission(); m.qr_result = _qr(ex=0.3, in_av=False)
    d = _new_dive(); run(d.update(m))
    check("a QR read OUTSIDE the target area does NOT complete the mission",
          m.changed is None and m.qr_dive_report is None,
          "transition=%s" % m.changed)
    check("  ...but it IS used for centering", m.vehicle.last[0] > 0,
          "roll=%+.1f" % m.vehicle.last[0])

    # ⚠️ BU DAVRANIŞ BİLEREK DEĞİŞTİRİLDİ (2026-08-05).
    #    Dalış eskiden hedef alan içinde bir QR okunduğu anda PULL_UP'a
    #    geçiyordu. Ölçüldü: bunu yapmak uçuş başına YALNIZCA 1 okunabilir
    #    kare topluyordu ve o karede QR 70 px'ti - okuma eşiğinin tam
    #    üzerinde. Şartname bir kare istiyor, ama sıfır payla çalışmak sahada
    #    kırılgandır. Dalış artık QRDIVE_QR_CONTINUE_ALTITUDE_M'ye kadar
    #    devam ediyor ve daha çok, daha büyük kare topluyor.
    #    Şartname (s.20) buna izin veriyor: pencere dalış bitişi etrafında
    #    +-1 s'dir ve 32 m/s alçalmada 1 s 32 m eder, yani devam aralığı
    #    (6.7 m) rahatça içinde kalır.

    # (a) Devam eşiğinin ÜSTÜNDE: tespit kaydedilir ama henüz
    #     ÇIKILMAZ.
    _FakeTelD.rel_alt_m = config.QRDIVE_QR_CONTINUE_ALTITUDE_M + 5.0
    m = _FakeMission(); m.qr_result = _qr(ex=0.1, in_av=True)
    d = _new_dive(); run(d.update(m))
    check("QR inside the area, ABOVE the threshold -> CONTINUE (no exit)",
          m.changed is None, "transition=%s (alt=%.1f)" % (
              m.changed, _FakeTelD.rel_alt_m))

    # (b) Devam eşiğinin ALTINDA: çık ve paketi damgala.
    _FakeTelD.rel_alt_m = config.QRDIVE_QR_CONTINUE_ALTITUDE_M - 1.0
    m = _FakeMission(); m.qr_result = _qr(ex=0.1, in_av=True)
    d = _new_dive(); run(d.update(m))
    check("QR inside the area, BELOW the threshold -> PULL_UP",
          m.changed == "PULL_UP", "transition=%s (alt=%.1f)" % (
              m.changed, _FakeTelD.rel_alt_m))
    check("qr_dive_report populated", m.qr_dive_report is not None,
          str(sorted(m.qr_dive_report.keys())) if m.qr_dive_report else "")
    check("  ...the packet carries the dive entry altitude (>=100)",
          m.qr_dive_report and m.qr_dive_report.get("entry_alt_m", 0) >= 100.0,
          "%.1f m" % (m.qr_dive_report or {}).get("entry_alt_m", 0))
    check("  ...the dive END time is stamped (the +-1 s window)",
          m.qr_dive_report and m.qr_dive_report.get("dive_end_wall", 0) > 0,
          "present" if (m.qr_dive_report or {}).get("dive_end_wall") else "MISSING")
    check("  ...the number of valid frames is recorded",
          m.qr_dive_report and "qr_frames" in m.qr_dive_report,
          "%s frames" % (m.qr_dive_report or {}).get("qr_frames"))

    # (c) TESPİT VAR ama QR KAYBOLDU: yine de çıkmalı.
    #     ⚠️ Bu kontrol `qr is not None` bloğunun içinde olsaydı, son karede
    #        QR'ı kaybetmek uçağı dalmaya devam ettirirdi - sessizce ve
    #        ölümcül biçimde.
    m = _FakeMission(); m.qr_result = _qr(ex=0.1, in_av=True)
    d = _new_dive()
    _FakeTelD.rel_alt_m = config.QRDIVE_QR_CONTINUE_ALTITUDE_M + 5.0
    run(d.update(m))                      # tespit kaydedildi
    m.qr_result = None                    # QR kayboldu
    _FakeTelD.rel_alt_m = config.QRDIVE_QR_CONTINUE_ALTITUDE_M - 1.0
    run(d.update(m))
    check("exits at the threshold even if the QR was lost",
          m.changed == "PULL_UP", "transition=%s" % m.changed)

    _FakeTelD.rel_alt_m = 60.0            # diğer testleri etkileme

    config.QRDIVE_PULLUP_ON_QR = previous_pullup
    print()


def main():
    print()
    test_p1()
    test_p2()
    test_p3()
    test_p4()
    print("=" * 76)
    ok = sum(1 for p in PASS if p)
    print("  RESULT: %d/%d" % (ok, len(PASS)))
    print("=" * 76)
    return 0 if ok == len(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
