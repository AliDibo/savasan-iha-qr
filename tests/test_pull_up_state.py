# tests/test_pull_up_state.py - uçağı yerden geri kaldıran durum.
#
#     python3 tests/test_pull_up_state.py
#
# ⚠️ BİR HATADAN DEĞİL, BİR KAPSAM ÖLÇÜMÜNDEN SONRA YAZILDI - tıpkı
#    test_approach_state.py gibi; bir hikâye uydurmak yerine bunu söylemeye değer.
#
#        states/pull_up_state.py     44 ifade          29 kaçırıldı     %34
#
#    %34'ü modül düzeyindeki importlar ve sınıf gövdesiydi. update()'in
#    tamamı - 49-93. satırlar, bu durumun verdiği her karar - hiçbir testte
#    çalışmamıştı. Bu toparlanmadır: DIVE 30 m'de devreder ve komuttan sonra
#    ölçülen irtifa kaybı 16.46 m'ye kadar çıkar, yani uçak ile yer arasında
#    elde yaklaşık 13 m ile duran şey
#    bu koddur.
#
# KENDİNİ BELLİ ETMEYECEK İKİ HATA:
#
#   1. PITCH'TE İŞARET HATASI. DIVE_PITCH_DEG -55 (burun aşağı) ve
#      PULL_UP_PITCH_DEG +25 (burun yukarı); ikisi config.py'de sekiz satır
#      arayla duruyor. İşareti yanlış yaparsanız durumun adı yine PULL_UP olur,
#      yine "climbing to 50.0m" loglar, yine temiz çıkar - yerin içine.
#   2. BİR TİKİ ATLAMAK. Bu durumun kendi docstring'i, duruş komutları gelmeyi
#      keserse MAVSDK offboard'un geri döndüğünü söyler. "Yalnızca bir şey
#      değiştiğinde gönder" türü her optimizasyon uçağı toparlanmanın ortasında
#      offboard'dan düşürür ve hiçbir hata oluşmaz.

from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from states.pull_up_state import PullUpState
from vehicle import VehicleCommandError

PASS = []


def check(label, cond, detail=""):
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def run(coro):
    import asyncio
    return asyncio.get_event_loop().run_until_complete(coro)


# ----------------------------------------------------------------------
class _NullLive:
    def start(self): pass

    def stop(self): pass

    def update(self, *a): pass


class _Tel:
    def __init__(self, rel_alt_m):
        self.rel_alt_m = rel_alt_m


class _StubQ:
    def __init__(self):
        self.items = []

    def put_nowait(self, x):
        self.items.append(x)


class _FakeVehicle:
    """Her komutu kaydeder. `fail_hold` / `fail_attitude` otopilotun reddetmesini
    sağlar; iki abort yolu bu şekilde çalıştırılır."""

    def __init__(self, fail_hold=False, fail_attitude=False):
        self.attitudes = []
        self.holds = 0
        self.fail_hold = fail_hold
        self.fail_attitude = fail_attitude

    async def set_attitude(self, roll_deg, pitch_deg, yaw_rate_deg_s, thrust):
        if self.fail_attitude:
            raise VehicleCommandError("simulated attitude refusal")
        self.attitudes.append((roll_deg, pitch_deg, yaw_rate_deg_s, thrust))

    async def hold(self, *args, **kwargs):
        if self.fail_hold:
            raise VehicleCommandError("simulated hold refusal")
        self.holds += 1


class _FakeMission:
    def __init__(self, rel_alt_m, vehicle=None):
        tel = _Tel(rel_alt_m)
        self.telemetry = type("S", (), {"get": staticmethod(lambda: tel)})()
        self.vehicle = vehicle if vehicle is not None else _FakeVehicle()
        self.perception_command_queue = _StubQ()
        self.changed = None

    async def _change_state(self, state):
        self.changed = state.name


def _state():
    pull_up = PullUpState()
    pull_up._live = _NullLive()
    return pull_up


# ======================================================================
# 1 - yukarısı hangi yön
# ======================================================================
def test_the_nose_goes_up():
    print("\n1) WHICH WAY THE NOSE GOES")
    climbing = config.PULL_UP_SAFE_ALTITUDE_M - 20.0
    mission = _FakeMission(climbing)
    run(_state().update(mission))

    check("an attitude command was sent", len(mission.vehicle.attitudes) == 1,
          "%d command(s)" % len(mission.vehicle.attitudes))
    roll, pitch, yaw_rate, thrust = mission.vehicle.attitudes[0]

    # ⚠️ BÜTÜN MESELE. Bu kuralda pozitif burun-yukarıdır, DIVE_PITCH_DEG'in
    #    negatif olmasının nedeni bu. "pitch == config değeri" doğrulamak, config
    #    kendisi yanlış işaretli olsa bile geçerdi, bu yüzden İŞARETİ dalışa
    #    karşı da doğrula.
    check("the commanded pitch is nose-UP (positive)", pitch > 0,
          "pitch=%+.1f deg" % pitch)
    check("...and the opposite sign to the dive",
          pitch * config.DIVE_PITCH_DEG < 0,
          "pull-up %+.1f vs dive %+.1f" % (pitch, config.DIVE_PITCH_DEG))
    check("it is the configured pull-up pitch",
          abs(pitch - config.PULL_UP_PITCH_DEG) < 1e-9,
          "%+.1f deg" % config.PULL_UP_PITCH_DEG)

    # ⚠️ Dalış sıfır gazla uçulur. 30 m'den, 16.46 m'ye kadarı çoktan
    #    harcanmışken sıfır gazla çıkmak bir tırmanış değildir.
    check("the throttle is opened for the climb", thrust > 0.0,
          "thrust=%.2f (the dive uses %.2f)" % (thrust, config.DIVE_THROTTLE))
    check("wings level during the recovery", abs(roll) < 1e-9,
          "roll=%+.1f" % roll)


# ======================================================================
# 2 - her tikte, istisnasız
# ======================================================================
def test_a_command_goes_out_every_tick():
    print("\n2) A COMMAND GOES OUT ON EVERY TICK")
    # ⚠️ Akış durursa MAVSDK offboard geri döner. Birbirinin aynısı on tik bir
    #    değil on komut üretmeli - "hiçbir şey değişmedi, atla" makul görünen ve
    #    ölümcül bir optimizasyondur.
    mission = _FakeMission(config.PULL_UP_SAFE_ALTITUDE_M - 20.0)
    pull_up = _state()
    for _ in range(10):
        run(pull_up.update(mission))
    check("10 identical ticks produced 10 commands",
          len(mission.vehicle.attitudes) == 10,
          "%d sent" % len(mission.vehicle.attitudes))
    check("...all of them the same command",
          len(set(mission.vehicle.attitudes)) == 1,
          "%d distinct" % len(set(mission.vehicle.attitudes)))
    check("and it never exited early", mission.changed is None,
          "transition=%s" % mission.changed)


# ======================================================================
# 3 - toparlanma ne zaman biter
# ======================================================================
def test_it_exits_at_the_safe_altitude():
    print("\n3) EXIT AT THE SAFE ALTITUDE, NOT BEFORE")
    safe = config.PULL_UP_SAFE_ALTITUDE_M

    below = _FakeMission(safe - 0.1)
    run(_state().update(below))
    check("just below the safe altitude -> keep climbing",
          below.changed is None and len(below.vehicle.attitudes) == 1,
          "transition=%s" % below.changed)

    at = _FakeMission(safe)
    run(_state().update(at))
    check("at the safe altitude -> HOLD", at.changed == "HOLD",
          "transition=%s" % at.changed)
    check("...the autopilot was actually commanded to hold",
          at.vehicle.holds == 1, "%d hold command(s)" % at.vehicle.holds)
    check("...and no attitude command was sent on that tick",
          not at.vehicle.attitudes,
          "%d attitude command(s)" % len(at.vehicle.attitudes))

    # ⚠️ Çıkış irtifası DIVE'ın devrettiği irtifaya eşit ya da altında olsaydı,
    #    bu durum ilk tikinde biterdi ve uçak dalışın düşürdüğü yerde
    #    bırakılırdı.
    check("the exit altitude is above where the dive hands over",
          safe > config.DIVE_PULL_UP_ALTITUDE_M,
          "%.1f m > %.1f m" % (safe, config.DIVE_PULL_UP_ALTITUDE_M))


# ======================================================================
# 4 - iki ret
# ======================================================================
def test_a_refused_command_aborts():
    print("\n4) A REFUSED COMMAND ABORTS, IT DOES NOT CARRY ON")
    # ⚠️ İki yol da önemli ve farklı anlarda başarısız oluyorlar. Reddedilen bir
    #    duruş komutu uçağın uçurulmadığı anlamına gelir; reddedilen bir hold ise
    #    toparlanmanın bittiği ama hiçbir şeyin devralmadığı anlamına gelir. İki
    #    durumda da HOLD'a devam etmek olmamış bir başarıyı bildirir.
    attitude_refused = _FakeMission(config.PULL_UP_SAFE_ALTITUDE_M - 20.0,
                                    vehicle=_FakeVehicle(fail_attitude=True))
    run(_state().update(attitude_refused))
    check("a refused attitude command -> ABORT",
          attitude_refused.changed == "ABORT",
          "transition=%s" % attitude_refused.changed)

    hold_refused = _FakeMission(config.PULL_UP_SAFE_ALTITUDE_M,
                                vehicle=_FakeVehicle(fail_hold=True))
    run(_state().update(hold_refused))
    check("a refused hold command -> ABORT, not HOLD",
          hold_refused.changed == "ABORT",
          "transition=%s" % hold_refused.changed)


# ======================================================================
# 5 - durumdan düzgünce çıkmak
# ======================================================================
def test_perception_is_stopped_on_the_way_out():
    print("\n5) PERCEPTION IS STOPPED ON THE WAY OUT")
    # APPROACH girişte algılamayı başlatır; bir şeyin onu durdurması gerekir,
    # yoksa kamera hattı uçuşun geri kalanı boyunca çalışmaya devam eder. Bu,
    # o çiftin diğer yarısıdır.
    mission = _FakeMission(config.PULL_UP_SAFE_ALTITUDE_M)
    pull_up = _state()
    run(pull_up.on_enter(mission))
    run(pull_up.on_exit(mission))
    check("a stop command was queued for perception",
          {"cmd": "stop"} in mission.perception_command_queue.items,
          str(mission.perception_command_queue.items))


if __name__ == "__main__":
    test_the_nose_goes_up()
    test_a_command_goes_out_every_tick()
    test_it_exits_at_the_safe_altitude()
    test_a_refused_command_aborts()
    test_perception_is_stopped_on_the_way_out()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
