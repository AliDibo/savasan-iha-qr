# tests/test_no_telemetry.py - telemetri hiç gelmediğinde görevin ne yaptığı
# ve kapatılmış emniyet denetleyicisi.
#
#     python3 tests/test_no_telemetry.py
#
# ⚠️ BU DOSYA BİLEREK AÇIK BIRAKILAN BİR AÇIĞI KİLİTLER; bu, açıklamayı
#    gerektirecek kadar alışılmadık bir durum.
#
#    telemetry.py kendi varsayılanlarını "emniyet denetleyicisi hiç
#    güncellenmemiş bir TelemetryData'yı reddetsin diye güvenli/geçersiz değerler" olarak belgeler.
#    Bu cümle mission_controller.py'nin devre dışı bıraktığı bir savunmaya
#    dayanır: SafetyChecker.check çağrısı yorum satırına alınmıştır ve ona
#    göre davranacak dal `if False:` içine sarılmıştır.
#
#    README bunu "Known gaps" altında söylüyor ve gerçek sorunu da kabul
#    ediyor: "kapalı olduğunu hiçbir şey test etmiyor". Yani çalışan sistem
#    hakkındaki bir iddia yalnızca yazıya dayanıyordu. Bu dosya onu ölçüyor.
#
#    `if False:` TAŞIYICIDIR, bir gözden kaçma değil. Ölçüldü: irtifa
#    kontrolünün yerde olmak diye bir kavramı yok ve emniyet geçişinden
#    yalnızca IDLE ve ABORT muaf; bu yüzden denetleyiciyi yazıldığı gibi
#    açmak görevi her kalkışta abort eder. Aşağıdaki 3. bölüm bir
#    TUZAK TELİDİR: başarısız olursa hiçbir şey bozulmamıştır - biri
#    denetleyiciyi açmıştır ve devam etmeden önce bu yorumu ve README'yi okumalıdır.

from __future__ import annotations

import ast
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import logging
logging.disable(logging.CRITICAL)

import config
from safety import SafetyChecker
from telemetry import TelemetryData, TelemetryStore
from utils.geo_utils import distance_m

PASS = []


def check(label, cond, detail=""):
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def run(coro):
    import asyncio
    return asyncio.get_event_loop().run_until_complete(coro)


# ======================================================================
# 1 - hiç gelmemiş telemetri öyle olduğu anlaşılır olmalı
# ======================================================================
def test_never_updated_telemetry_is_recognisable():
    print("\n1) TELEMETRY THAT NEVER ARRIVED")
    fresh_from_the_box = TelemetryData()

    # ⚠️ "VERİ YOK" SİNYALİNİ TAŞIYAN TEK ALAN YAŞTIR.
    #    Konum varsayılanı 0.0/0.0, irtifa 0.0 - hiçbir aritmetiğin gerçek bir
    #    okumadan ayırt edemeyeceği gayet sıradan sayılar. last_update_time
    #    bir gün "yaş mantıklı olsun" diye varsayılan olarak time.monotonic()
    #    alsaydı, hiç gelmemiş telemetri kalıcı olarak TAZE görünürdü ve
    #    projedeki her bayatlık kontrolü işlevsiz hale gelirdi.
    check("age of never-updated telemetry is infinite",
          fresh_from_the_box.age_s == float("inf"),
          "age=%s" % fresh_from_the_box.age_s)
    check("...which is over the staleness limit",
          fresh_from_the_box.age_s > config.MAX_TELEMETRY_AGE_S,
          "limit=%.1f s" % config.MAX_TELEMETRY_AGE_S)
    check("groundspeed of never-updated telemetry is 0",
          fresh_from_the_box.groundspeed_m_s == 0.0)

    # Yanlış-pozitif koruması: veri geldiğinde yaş sonlu hale gelmeli, yoksa
    # yukarıdaki kontrol düpedüz bozuk bir depoda da geçerdi.
    store = TelemetryStore()
    store.update_position(47.0, 8.0, 500.0, 120.0)
    updated = store.get()
    check("age becomes finite after one update",
          updated.age_s < 1.0, "age=%.4f s" % updated.age_s)

    # get() bir KOPYA vermeli, yoksa FSM bir tikin ortasında altından değişen
    # alanları okur.
    snapshot = store.get()
    store.update_position(0.0, 0.0, 0.0, 0.0)
    check("get() returns a snapshot, not a live reference",
          snapshot.rel_alt_m == 120.0, "%.1f m" % snapshot.rel_alt_m)


# ======================================================================
# 2 - denetleyici çalışsaydı onu reddederdi
# ======================================================================
def test_the_checker_would_reject_it():
    print("\n2) WHAT THE SAFETY CHECKER WOULD SAY")
    checker = SafetyChecker()

    result = checker.check(TelemetryData())
    check("never-updated telemetry is rejected", not result.ok, result.reason)
    # SIRA önemli: önce bayatlık kontrol edilir, yani operatörün göreceği
    # mesaj o olur. Kopmuş bir bağlantı için "irtifa çok düşük" bildirmek
    # onu yanlış yere baktırırdı.
    check("...and the reason given is staleness, not altitude",
          "stale" in result.reason.lower(), result.reason)

    # Taze, havada, makul hız -> geçer. Bu olmadan yukarıdaki bölüm her şeyi
    # reddeden bir denetleyicide de geçerdi.
    import time
    ok_tel = TelemetryData(rel_alt_m=120.0, vel_north_m_s=30.0,
                           last_update_time=time.monotonic())
    check("fresh and airborne passes", checker.check(ok_tel).ok,
          checker.check(ok_tel).reason)

    # ⚠️ `if False:`'IN ARKASINDAKİ ÖLÇÜM BU. İrtifa kontrolünün "yerde"
    #    diye bir kavramı yok, bu yüzden pistte duran tamamen sağlıklı bir uçak
    #    ondan geçemez.
    on_the_ground = TelemetryData(rel_alt_m=0.0,
                                  last_update_time=time.monotonic())
    ground_result = checker.check(on_the_ground)
    check("fresh telemetry ON THE GROUND is rejected too",
          not ground_result.ok, ground_result.reason)
    check("...and that is the altitude check, not staleness",
          "altitude" in ground_result.reason.lower(), ground_result.reason)

    climbing_out = TelemetryData(rel_alt_m=2.0,
                                 last_update_time=time.monotonic())
    check("seconds into the climb it is still rejected",
          not checker.check(climbing_out).ok,
          checker.check(climbing_out).reason)
    just_above = TelemetryData(rel_alt_m=config.MIN_REL_ALT_M + 0.1,
                               last_update_time=time.monotonic())
    check("just above the floor it passes", checker.check(just_above).ok,
          "%.1f m >= %.1f m" % (just_above.rel_alt_m, config.MIN_REL_ALT_M))

    overspeed = TelemetryData(rel_alt_m=120.0,
                              vel_north_m_s=config.MAX_GROUNDSPEED_M_S + 10.0,
                              last_update_time=time.monotonic())
    check("overspeed is rejected", not checker.check(overspeed).ok,
          checker.check(overspeed).reason)


# ======================================================================
# 3 - TUZAK TELİ: denetleyici oluşturuluyor ama ona danışılmıyor
# ======================================================================
def _checker_sites():
    """mission_controller'ın denetleyiciyi nerede OLUŞTURDUĞU ve nerede ÇAĞIRDIĞI.

    grep yerine ayrıştırılır, çünkü yorum kod değildir: o dosyadaki çağrı
    yorum satırına alınmış ve `grep _safety.check` farkı ayırt edemez. ast
    yalnızca Python'un gerçekte çalıştıracağını görür.

    ⚠️ Kaynak inceleme ve bilerek kullanılıyor. Sabitlenen iddia çalışan
       programın şekliyle ilgili - "bu denetleyici oluşturuluyor ve kararı hiç
       okunmuyor" - ve alternatifi, gerçek bir tik döngüsü sürmek, bağlı bir
       otopilot gerektirir.
    """
    source = open(os.path.join(ROOT, "processes", "mission_controller.py"),
                  encoding="utf-8").read()
    built, called = [], []
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target])
            value = node.value
            for target in targets:
                if (isinstance(target, ast.Attribute)
                        and target.attr == "_safety"
                        and isinstance(value, ast.Call)
                        and isinstance(value.func, ast.Name)
                        and value.func.id == "SafetyChecker"):
                    built.append(node.lineno)
        if (isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == "check"
                and isinstance(node.func.value, ast.Attribute)
                and node.func.value.attr == "_safety"):
            called.append(node.lineno)
    return built, called


def test_the_checker_is_built_but_never_consulted():
    print("\n3) TRIPWIRE - THE CHECKER IS BUILT AND NOT CONSULTED")
    built, called = _checker_sites()

    # ⚠️ __init__'te DEĞİL, _loop() içinde oluşturuluyor - bir MissionController
    #    oluşturmak size bir denetleyici vermez. Bu test önce tersini iddia etti
    #    ve başarısız oldu; bu gerçek böyle bulundu.
    #
    #    "Devre dışı" ile "silinmiş"i ayırmak önemli: denetleyiciyi tamamen
    #    kaldırmak farklı bir değişikliktir ve "hiçbir şey onu çağırmıyor"u
    #    sessizce sağlamak yerine burada farklı görünmelidir.
    check("mission_controller still constructs a SafetyChecker",
          len(built) == 1, "line %s" % (built or "NOWHERE - it was removed"))

    check("...and nothing in the tick loop consults it",
          not called,
          "call sites: %s" % (called or "none - the gap is where the README says"))


# ======================================================================
# 4 - peki dalışı ne koruyor? bilerek hiçbir şey - ölç
# ======================================================================
class _Tel:
    def __init__(self, lat, lon, rel_alt_m):
        self.latitude_deg = lat
        self.longitude_deg = lon
        self.rel_alt_m = rel_alt_m


class _NullLive:
    def start(self): pass

    def stop(self): pass

    def update(self, *a): pass


class _FakeMission:
    def __init__(self, tel):
        self.telemetry = type("S", (), {"get": staticmethod(lambda: tel)})()
        self.changed = None

    async def _change_state(self, state):
        self.changed = state.name


def test_approach_does_not_dive_on_absent_telemetry():
    print("\n4) WITH THE CHECKER OFF, WHAT STOPS A DIVE ON NO DATA")
    from states.approach_state import ApproachState

    empty = TelemetryData()          # 0.0 / 0.0, varsayılanlar
    gulf_of_guinea = distance_m(empty.latitude_deg, empty.longitude_deg,
                                config.TARGET_LATITUDE_DEG,
                                config.TARGET_LONGITUDE_DEG)

    state = ApproachState()
    state._live = _NullLive()
    state._command_sent = True       # en sert durum: zaten arm edilmiş
    mission = _FakeMission(_Tel(empty.latitude_deg, empty.longitude_deg,
                                empty.rel_alt_m))
    run(state.update(mission))

    # ⚠️ BUNUN GERÇEKTE NE OLDUĞUNU SÖYLE. Dalış tetiklenmiyor, ama telemetrinin
    #    gelip gelmediğini bir şey kontrol ettiği için değil. (0, 0) Gine
    #    Körfezi'nde gerçek bir nokta ve hedeften binlerce kilometre uzakta
    #    olduğu için mesafe testi başarısız oluyor. Bu rahat bir paya sahip
    #    bir şans, bir koruma değil - ve onu şans olarak yazmak bu kontrolün
    #    amacı.
    check("no dive on never-updated telemetry", mission.changed is None,
          "transition=%s" % mission.changed)
    check("...because (0,0) is %.0f km away, not because anything checked"
          % (gulf_of_guinea / 1000.0),
          gulf_of_guinea > 100.0 * config.APPROACH_DIVE_ARM_DISTANCE_M,
          "%.0f m vs an arm distance of %.1f m" % (
              gulf_of_guinea, config.APPROACH_DIVE_ARM_DISTANCE_M))

    # İrtifa kapısı da onu kurtarmazdı: 0.0 m dalış giriş eşiğinin altında,
    # yani mesafe testi boş telemetriyle bir gün geçseydi durum dalmak yerine
    # ABORT ederdi. İkisinden hangisinin gerçekten taşıyıcı olduğunu bilmeye
    # değer.
    check("the altitude gate would refuse it as well",
          empty.rel_alt_m < config.DIVE_MIN_ENTRY_ALTITUDE_M,
          "%.1f m < %.1f m" % (empty.rel_alt_m,
                               config.DIVE_MIN_ENTRY_ALTITUDE_M))


if __name__ == "__main__":
    test_never_updated_telemetry_is_recognisable()
    test_the_checker_would_reject_it()
    test_the_checker_is_built_but_never_consulted()
    test_approach_does_not_dive_on_absent_telemetry()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
