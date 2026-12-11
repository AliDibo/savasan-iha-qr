# tests/test_approach_state.py - NE ZAMAN dalılacağına karar veren durum.
#
#     python3 tests/test_approach_state.py
#
# ⚠️ BU, BİR HATADAN SONRA YAZILMADI. Bir KAPSAM ÖLÇÜMÜNDEN sonra yazıldı ve
#    bunu söylemek önemli, çünkü buradaki diğer her test dosyası gerçek bir
#    hatayla açılıyor ve bir hata uydurmak bu deponun karşı çıktığı
#    sahtekârlığın ta kendisi olurdu.
#
#    Ölçüldü (coverage 7.15.3, `coverage run --source=. -m pytest tests/`):
#
#        states/approach_state.py     51 ifade          51 kaçırıldı     %0
#
#    Tek bir satır çalışmadı. Modül test takımı tarafından import bile
#    edilmemişti. Bu, APPROACH_DIVE_ARM_DISTANCE_M'yi - bütün bu deponun
#    konusu olan sayıyı - ve bir dalış ile bir abort arasında duran irtifa
#    kapısını tutan durum.
#
#    test_state_construction.py'DEN NEDEN KAÇTI: o dosya yalnızca HARİCİ bir
#    komutla ulaşılabilen durumları listeleyen TRANSITION_TABLE'ı dolaşır.
#    Görev tam olarak iki komut alır (`takeoff`, `align`), yani APPROACH,
#    DIVE ve PULL_UP - tüm dalış zinciri - onun dışında kaldı. O dosyanın
#    var olmasına neden olan hata (TakeoffState config'i import etmeden
#    kullanıyordu, oluşturmak NameError fırlatıyordu ve uçak kalkamıyordu)
#    bugün bu durumda olabilirdi ve hiçbir şey fark etmezdi.
#
# BURADA NE KİLİTLENİYOR ve her biri neden sessizce başarısız olabilir:
#
#   1. Dalış TÜRETİLMİŞ mesafede kurulur. Ters çevrilmiş bir karşılaştırma
#      (`<=` yerine `>=`) bu takımdaki diğer her testi geçer ve hiç dalmaz.
#   2. Çok alçak -> DIVE değil ABORT. Hiç çalışmamış bir emniyet dalı.
#   3. Yaklaşma waypoint'i kabul edilene kadar hiçbir şey olmaz.
#   4. Hayalet waypoint hedefin ÖTESİNE gider. Bir işaret hatası onu uçak
#      ile hedefin arasına koyar, böylece uçak hedefe varmadan düzleşir.
#   5. İrtifa GÖRELİ olarak komut edilir. goto_location'a AMSL olmayan bir
#      sayı vermek gerçek bir hataydı (bkz. test_preconditions.py'deki P2);
#      bu durumun dönüştüren metodu çağırdığını hiçbir şey kontrol etmiyordu.
#   6. Reddedilen bir waypoint YAYILIR, böylece FSM sonsuza kadar
#      APPROACH'ta kalmak yerine ABORT'a geri dönebilir.

from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from states.approach_state import ApproachState
from utils.geo_utils import distance_m, offset_lat_lon
from vehicle import VehicleCommandError

PASS = []


def check(label, cond, detail=""):
    # ⚠️ `assert` önemli: bu yardımcı eskiden yalnızca yazdırıyordu, yani bir
    #    kontrol ekranda FAIL derken pytest yeşil kalabiliyordu.
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def run(coro):
    import asyncio
    return asyncio.get_event_loop().run_until_complete(coro)


# ----------------------------------------------------------------------
# Gerçeğin yerine geçebilecek en küçük sahteler
# ----------------------------------------------------------------------
class _NullLive:
    """rich.Live terminale yazar. Dalış kararı ona bağlı değildir ve bir test
    çalışması içindeki canlı bir ekran pytest'in çıktı yakalamasıyla çatışır."""
    def start(self): pass
    def stop(self): pass
    def update(self, *a): pass


class _Tel:
    def __init__(self, lat, lon, rel_alt_m):
        self.latitude_deg = lat
        self.longitude_deg = lon
        self.rel_alt_m = rel_alt_m


class _StubQ:
    def __init__(self):
        self.items = []

    def put_nowait(self, x):
        self.items.append(x)


class _FakeVehicle:
    """Hangi metodun neyle çağrıldığını kaydeder. `refuse=True` otopilotun
    waypoint'i reddetmesini sağlar; bu, 6. kontroldür."""
    def __init__(self, refuse=False):
        self.rel_calls = []
        self.abs_calls = []
        self.refuse = refuse

    async def goto_location_rel(self, lat, lon, rel_alt_m, yaw_deg=0.0):
        if self.refuse:
            raise VehicleCommandError("simulated autopilot refusal")
        self.rel_calls.append((lat, lon, rel_alt_m))

    async def goto_location(self, lat, lon, abs_alt_m, yaw_deg=0.0):
        self.abs_calls.append((lat, lon, abs_alt_m))


class _FakeMission:
    def __init__(self, tel, vehicle=None):
        self.telemetry = type("S", (), {"get": staticmethod(lambda: tel)})()
        self.vehicle = vehicle if vehicle is not None else _FakeVehicle()
        self.perception_command_queue = _StubQ()
        self.changed = None

    async def _change_state(self, state):
        self.changed = state.name


def _west_of_target(metres):
    """Hedefin `metres` batısında bir konum, yani ona doğru tam doğuya uçuluyor."""
    return offset_lat_lon(config.TARGET_LATITUDE_DEG,
                          config.TARGET_LONGITUDE_DEG, 0.0, -metres)


def _armed_approach():
    """Waypoint'i zaten kabul edilmiş bir APPROACH."""
    state = ApproachState()
    state._live = _NullLive()
    state._command_sent = True
    return state


def _decision_at(offset_m, rel_alt_m=None):
    """Hedefin `offset_m` batısından tek bir APPROACH tiki çalıştırır.
    Geçiş yaptığı durumun adını ya da None döndürür."""
    if rel_alt_m is None:
        rel_alt_m = config.APPROACH_SAFE_ALTITUDE_M
    lat, lon = _west_of_target(offset_m)
    mission = _FakeMission(_Tel(lat, lon, rel_alt_m))
    run(_armed_approach().update(mission))
    return mission.changed


# ======================================================================
# 1 - tetik mesafesi
# ======================================================================
def test_dive_arms_at_the_derived_distance():
    print("\n1) THE DIVE ARMS AT THE DERIVED DISTANCE")
    # Tetik artık irtifaya bağlı (config.approach_arm_distance_m); bu test
    # APPROACH_SAFE_ALTITUDE_M'de ölçer, _decision_at'in varsayılanı da o.
    arm = config.approach_arm_distance_m(config.APPROACH_SAFE_ALTITUDE_M)

    check("well outside the arm distance -> no transition",
          _decision_at(arm + 20.0) is None,
          "%.1f m > %.1f m" % (arm + 20.0, arm))
    check("well inside the arm distance -> DIVE",
          _decision_at(arm - 20.0) == "DIVE",
          "%.1f m <= %.1f m" % (arm - 20.0, arm))

    # ⚠️ Yukarıdaki iki kontrol yalnızca davranışın eşikten uzakta farklı
    #    olduğunu kanıtlar. Sabit 60 m ya da 150 m olsaydı da geçerlerdi.
    #    Bu yüzden koda verilen sayıyı doğrulamak yerine devrin gerçekte
    #    nerede olduğunu ÖLÇ: kararın değiştiği mesafeyi ikiye bölerek bul
    #    ve config değeriyle karşılaştır.
    #    Bu, yanlış bir sabiti, ters bir karşılaştırmayı ve bir birim hatasını
    #    tek kontrolle yakalar.
    low, high = 50.0, 200.0                   # alçak dalar, yüksek dalmaz
    assert _decision_at(low) == "DIVE" and _decision_at(high) is None, \
        "the bracket for the bisection is wrong"
    for _ in range(40):
        mid = 0.5 * (low + high)
        if _decision_at(mid) == "DIVE":
            low = mid
        else:
            high = mid

    # İkiye bölme düz-Dünya ofsetiyle çalıştı; durum ise küresel bir mesafe
    # ölçer. Karşılaştırmadan önce dönüştür, böylece ikisi aynı ölçütü kullanır.
    lat, lon = _west_of_target(0.5 * (low + high))
    measured = distance_m(lat, lon, config.TARGET_LATITUDE_DEG,
                          config.TARGET_LONGITUDE_DEG)
    check("the measured handover distance IS the configured one",
          abs(measured - arm) < 1.0,
          "measured %.3f m vs config %.3f m (diff %.3f)" % (
              measured, arm, measured - arm))

    # Ve yapılandırılmış olan TÜRETİLMİŞ kalmalı, elle yazılmış değil.
    import dive_geometry
    derived = dive_geometry.trigger_distance_m(config._DIVE_PROFILE)
    check("the fallback constant still comes from dive_geometry, not by hand",
          abs(config.APPROACH_DIVE_ARM_DISTANCE_M - derived) < 1e-9,
          "%.6f m" % derived)


def _handover_at_alt(rel_alt_m):
    low, high = 50.0, 250.0
    for _ in range(40):
        mid = 0.5 * (low + high)
        if _decision_at(mid, rel_alt_m) == "DIVE":
            low = mid
        else:
            high = mid
    lat, lon = _west_of_target(0.5 * (low + high))
    return distance_m(lat, lon, config.TARGET_LATITUDE_DEG,
                      config.TARGET_LONGITUDE_DEG)


def test_trigger_follows_the_entry_altitude():
    """2026-12-02: 118 m'den sabit 108 m'de dalınca QR kadrajın altında kaldı.
    Daha yüksekten giren uçak daha ERKEN dalmalı; 110 m'de bilinen iyi
    değere (108 m) yakın kalmalı.

    2026-12-04: 118 m'den ~118 m tetikle de QR kadrajın altında kaldı (60 m'de
    hedef 47 m'deydi, burun ekseni 62 m'yi gösteriyordu); açılar yeniden
    ölçüldü; ikinci düzeltmede tetik bilerek erken: 118 m -> ~146 m.

    2026-12-06: burun sınırı 55, hedef 35 m'de burnun 8 derece altında;
    sim'de 118-120 m girişte tetik 105.8-106.7 m -> 30/29/32 okuma."""
    import math
    d110 = _handover_at_alt(110.0)
    d118 = _handover_at_alt(118.5)
    assert abs(d118 - 106.5) < 3.0, d118
    expected = (118.5 - 110.0) / math.tan(math.radians(config.TRIGGER_PATH_ANGLE_DEG))
    assert abs((d118 - d110) - expected) < 1.0, (d110, d118, expected)


def test_trigger_falls_back_to_the_constant():
    prev = config.APPROACH_ALTITUDE_AWARE_TRIGGER
    try:
        config.APPROACH_ALTITUDE_AWARE_TRIGGER = False
        assert abs(_handover_at_alt(118.5) - config.APPROACH_DIVE_ARM_DISTANCE_M) < 1.0
    finally:
        config.APPROACH_ALTITUDE_AWARE_TRIGGER = prev
    for bad in (None, float("nan"), 30.0):
        assert config.approach_arm_distance_m(bad) == config.APPROACH_DIVE_ARM_DISTANCE_M


# ======================================================================
# 2 - irtifa kapısı
# ======================================================================
def test_too_low_aborts_instead_of_diving():
    print("\n2) TOO LOW INSIDE THE ARM DISTANCE -> ABORT, NOT DIVE")
    # ⚠️ Bu test var olmadan önce hiç çalışmadı. Giriş irtifasının altından
    #    dalmak, doğru cevabın vazgeçmek olduğu tek durumdur: pull-up tabanı
    #    30 m ve pull-up komutundan sonra ölçülen irtifa kaybı 16.46 m'ye kadar,
    #    yani harcanacak yer yok.
    floor = config.DIVE_MIN_ENTRY_ALTITUDE_M
    # Tetik irtifaya bağlı: "içeride", taban irtifasındaki tetiğin içi demek.
    inside = min(config.APPROACH_DIVE_ARM_DISTANCE_M,
                 config.approach_arm_distance_m(floor + 0.1)) - 10.0

    check("just below the entry altitude -> ABORT",
          _decision_at(inside, rel_alt_m=floor - 0.1) == "ABORT",
          "alt=%.1f m < %.1f m" % (floor - 0.1, floor))
    # Yanlış-pozitif koruması: koşulsuz ABORT eden bir durum da yukarıdaki
    # kontrolü geçerdi.
    check("just above the entry altitude -> DIVE",
          _decision_at(inside, rel_alt_m=floor + 0.1) == "DIVE",
          "alt=%.1f m >= %.1f m" % (floor + 0.1, floor))
    check("outside the arm distance, too low -> still nothing",
          _decision_at(config.APPROACH_DIVE_ARM_DISTANCE_M + 20.0,
                       rel_alt_m=floor - 50.0) is None,
          "the altitude gate must not fire on its own")


# ======================================================================
# 3 - waypoint kabul edilmeden önce hiçbir şey olmaz
# ======================================================================
def test_no_transition_before_the_waypoint_was_accepted():
    print("\n3) NOTHING HAPPENS UNTIL THE WAYPOINT IS ACCEPTED")
    # ⚠️ goto_location_rel başarısız olduysa _command_sent False kalır ve uçak
    #    hiç yaklaşma uçmuyordur. Dalışı yalnızca mesafeye bakarak kurmak,
    #    bilinmeyen bir duruştan dalışa girmek olurdu.
    lat, lon = _west_of_target(1.0)          # 1 m uzakta: olabildiğince içeride
    mission = _FakeMission(_Tel(lat, lon, config.APPROACH_SAFE_ALTITUDE_M))
    state = ApproachState()
    state._live = _NullLive()                # _command_sent False bırakıldı
    run(state.update(mission))
    check("1 m from the target but no waypoint sent -> no transition",
          mission.changed is None, "transition=%s" % mission.changed)


# ======================================================================
# 4, 5 - on_enter'ın gerçekte ne komut ettiği
# ======================================================================
def _enter_from(offset_m, vehicle=None):
    lat, lon = _west_of_target(offset_m)
    mission = _FakeMission(_Tel(lat, lon, config.APPROACH_SAFE_ALTITUDE_M),
                           vehicle=vehicle)
    state = ApproachState()
    state._live = _NullLive()
    run(state.on_enter(mission))
    return state, mission


def test_ghost_waypoint_goes_beyond_the_target():
    print("\n4) THE GHOST WAYPOINT IS BEYOND THE TARGET")
    # ⚠️ Hayalet waypoint'in amacı, hedefe varıp üzerinde düzleşmek yerine
    #    oturmuş düz bir çizgide hedefin İÇİNDEN geçmektir. Kerterizi yanlışlıkla
    #    ters çevirirseniz waypoint uçak ile hedefin arasına düşer - uçak o
    #    zaman ERKEN düzleşir ve hiçbir hata oluşmaz: yalnızca hiç
    #    dalamaz.
    #
    #    ⚠️ approach_state.py'deki yorum "along the reverse bearing (from target
    #       back toward drone)" diyor. Kod o parantezin tersini yapıyor ve
    #       doğru olan kod. Yoruma dayanarak tartışmak yerine burada
    #       ölçüldü.
    away = 1000.0
    state, mission = _enter_from(away)
    ghost_lat, ghost_lon, _ = mission.vehicle.rel_calls[0]
    lat, lon = _west_of_target(away)

    to_target = distance_m(lat, lon, config.TARGET_LATITUDE_DEG,
                           config.TARGET_LONGITUDE_DEG)
    to_ghost = distance_m(lat, lon, ghost_lat, ghost_lon)
    past = distance_m(config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
                      ghost_lat, ghost_lon)

    check("the ghost is FARTHER from the aircraft than the target is",
          to_ghost > to_target,
          "aircraft->ghost %.1f m > aircraft->target %.1f m" % (to_ghost, to_target))
    check("it sits the configured distance past the target",
          abs(past - config.APPROACH_GHOST_DISTANCE_M) < 1.0,
          "target->ghost %.1f m (config %.1f)" % (
              past, config.APPROACH_GHOST_DISTANCE_M))
    check("aircraft, target and ghost are on one line",
          abs(to_ghost - (to_target + past)) < 1.0,
          "%.1f vs %.1f + %.1f" % (to_ghost, to_target, past))


def test_the_approach_altitude_is_commanded_relative():
    print("\n5) THE APPROACH ALTITUDE IS COMMANDED RELATIVE")
    # ⚠️ test_preconditions.py'deki P2, goto_location_rel'in doğru dönüştürdüğünü
    #    kanıtlar. BU durumun onu çağırdığını hiçbir şey kanıtlamıyordu. Onu
    #    tekrar goto_location'a çevirmek o testi yeşil bırakır ve waypoint'i PX4
    #    SITL varsayılan sahasında (Zürih, 488 m) yerin 388 m altına koyar.
    state, mission = _enter_from(1000.0)
    check("goto_location_rel was called exactly once",
          len(mission.vehicle.rel_calls) == 1,
          "%d call(s)" % len(mission.vehicle.rel_calls))
    check("the AMSL method was NOT called",
          not mission.vehicle.abs_calls,
          "%d call(s)" % len(mission.vehicle.abs_calls))
    check("the commanded altitude is APPROACH_SAFE_ALTITUDE_M",
          abs(mission.vehicle.rel_calls[0][2]
              - config.APPROACH_SAFE_ALTITUDE_M) < 1e-9,
          "%.1f m" % mission.vehicle.rel_calls[0][2])
    check("the waypoint is marked as sent", state._command_sent is True)

    # Algılama dalıştan önce QR'a çevrilmeli, yoksa kamera tüm alçalma boyunca
    # yanlış şeyi arar.
    cmds = mission.perception_command_queue.items
    check("perception was put into QR mode and started",
          {"cmd": "set_mode", "mode": "qr"} in cmds and {"cmd": "start"} in cmds,
          str(cmds))


# ======================================================================
# 6 - reddedilen bir waypoint yayılmalı
# ======================================================================
def test_a_refused_waypoint_propagates():
    print("\n6) A REFUSED WAYPOINT PROPAGATES")
    # ⚠️ approach_state VehicleCommandError'ı yalnızca loglamak için yakalar,
    #    sonra _change_state ABORT'a geri dönebilsin diye yeniden fırlatır. O
    #    `raise`'i yutmaya çevirmek uçağı waypoint'siz ve hatasız sonsuza kadar
    #    APPROACH'ta bırakır - bu projenin sürekli karşılaştığı sessiz
    #    başarısızlık.
    lat, lon = _west_of_target(1000.0)
    mission = _FakeMission(_Tel(lat, lon, config.APPROACH_SAFE_ALTITUDE_M),
                           vehicle=_FakeVehicle(refuse=True))
    state = ApproachState()
    state._live = _NullLive()

    raised = False
    try:
        run(state.on_enter(mission))
    except VehicleCommandError:
        raised = True
    check("a refusal is re-raised, not swallowed", raised)
    check("the waypoint is NOT marked as sent", state._command_sent is False,
          "_command_sent=%s" % state._command_sent)

    # ...ve gönderilmediğinde tik, hedefin tam üstünde bile etkisiz kalır.
    lat, lon = _west_of_target(1.0)
    mission2 = _FakeMission(_Tel(lat, lon, config.APPROACH_SAFE_ALTITUDE_M))
    run(state.update(mission2))
    check("a failed approach cannot fall into a dive",
          mission2.changed is None, "transition=%s" % mission2.changed)


if __name__ == "__main__":
    test_dive_arms_at_the_derived_distance()
    test_too_low_aborts_instead_of_diving()
    test_no_transition_before_the_waypoint_was_accepted()
    test_ghost_waypoint_goes_beyond_the_target()
    test_the_approach_altitude_is_commanded_relative()
    test_a_refused_waypoint_propagates()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
