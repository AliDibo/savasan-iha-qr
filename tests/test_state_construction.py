# tests/test_state_construction.py - her FSM durumu gerçekten OLUŞTURULABİLİYOR mu?
#
#     python3 tests/test_state_construction.py
#
# ⚠️ BU TEST GERÇEK BİR HATADAN SONRA YAZILDI (2026-08-05).
#
#    states/takeoff_state.py `config.TAKEOFF_ALTITUDE_M`'yi kullanıyordu ama
#    `import config` yoktu. Bu yüzden TakeoffState() oluşturmak NameError
#    fırlatıyordu ve UÇAK HİÇBİR KOŞULDA KALKAMIYORDU.
#
#    NEDEN SESSİZDİ: CommandRouter durum oluşturmayı try/except içine alır
#    (command_router.py:106) ve çökmeyi bir UYARIYA çevirir:
#        "Command rejected: Failed to instantiate TakeoffState:
#         name 'config' is not defined"
#    Program çökmez; komut yalnızca sessizce reddedilir. Logu okumayan biri
#    "neden kalkmıyor" diye saatler harcar.
#
#    NEDEN HİÇBİR TEST YAKALAMADI: mevcut testlerin hiçbiri durumları
#    OLUŞTURMUYORDU - hepsi algılama ve geometri fonksiyonlarını deniyordu.
#    Bir modülü import etmek, içindeki bir sınıfın örneklenebildiğini
#    KANITLAMAZ: NameError import anında değil, çağrı anında oluşur.
#
#    Gerileme, _target_alt_m bir sabit değerden config'e taşındığında import
#    birlikte eklenmeyince geldi.
#
# ⚠️ VE SONRA BU DOSYANIN KENDİSİ İDDİA ETTİĞİNİN GERİSİNDE KALDI.
#
#    Yalnızca HARİCİ bir komutun ulaşabildiği durumları listeleyen
#    TRANSITION_TABLE'ı dolaşıyordu. Görev iki komut kabul eder, yani tablo
#    states/'teki 9 somut durumun 6'sını kapsar. Dışarıda bıraktığı üçü
#    APPROACH, DIVE ve PULL_UP'tı - tüm dalış zinciri, yani bu deponun
#    konusu. Kapsam ölçümü buna bir sayı koydu: approach_state.py %0'daydı,
#    hiçbir test tarafından import edilmemişti.
#
#    Yani bu dosyanın yakalamak için var olduğu hatanın aynısı dalışı
#    tetikleyen durumda olabilirdi ve bu dosya yeşil kalırdı.
#    Aşağıdaki 5. bölüm tablo yerine paketi dolaşıyor.

from __future__ import annotations

import importlib
import inspect
import os
import pkgutil
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import states as states_package
from states.base_state import BaseState
from utils.command_router import TRANSITION_TABLE, CommandRouter

PASS = []


def check(label, cond, detail=""):
    # ⚠️ `assert` sonradan eklendi: bu yardımcı eskiden pytest'i başarısız
    #    KILMIYORDU, yani tek tek kontroller FAIL basarken takım yeşil kalıyordu.
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def test_every_state_can_be_constructed():
    print("\n1) CAN EVERY STATE CLASS BE CONSTRUCTED")
    failures = []
    for command, entry in sorted(TRANSITION_TABLE.items()):
        cls = entry["target"]
        try:
            instance = cls()
            check("%-10s -> %s()" % (command, cls.__name__), True,
                  "name=%s" % getattr(instance, "name", "?"))
        except Exception as exc:
            failures.append((cls.__name__, exc))
            check("%-10s -> %s()" % (command, cls.__name__), False,
                  "%s: %s" % (type(exc).__name__, exc))
    assert not failures, "states that could not be constructed: %s" % failures


def test_router_accepts_takeoff():
    print("\n2) DOES THE ROUTER ACCEPT 'takeoff' FROM IDLE")
    # Orijinal hata tam olarak burada ortaya çıktı: router ok=False döndürdü ve
    # neden bir NameError'dı. Bu senaryoyu kilitlemek bu testin var olmasının
    # tek nedeni.
    result = CommandRouter().resolve('{"command": "takeoff"}', "IDLE")
    check("command accepted", result.ok,
          "reason: %s" % (result.reason or "-"))
    check("target state produced", result.new_state is not None,
          "state: %s" % (result.new_state.name if result.new_state else "NONE"))
    assert result.ok, "takeoff was rejected from IDLE: %s" % result.reason


def test_router_accepts_align():
    print("\n3) DOES THE ROUTER ACCEPT 'align' FROM HOLD")
    result = CommandRouter().resolve('{"command": "align"}', "HOLD")
    check("command accepted", result.ok, "reason: %s" % (result.reason or "-"))
    assert result.ok, "align was rejected from HOLD: %s" % result.reason


def test_invalid_commands_are_rejected():
    print("\n4) ARE INVALID COMMANDS REJECTED (false-positive guard)")
    # Testin gerçekten bir şey ölçtüğünden emin olmak için: her komutu kabul
    # eden bir router işe yaramazdı.
    r1 = CommandRouter().resolve('{"command": "no_such_command"}', "IDLE")
    check("unknown command rejected", not r1.ok, r1.reason or "")
    r2 = CommandRouter().resolve('{"command": "takeoff"}', "DIVE")
    check("takeoff rejected from DIVE (allowed_from)", not r2.ok,
          r2.reason or "")


def _discover_states():
    """states/ altında tanımlanan her somut BaseState alt sınıfı.

    Burada bir liste tutmak yerine paket dolaşılarak bulunur: bir liste, her
    durum eklendiğinde güncellenmeyi gerektirirdi ve unutulma olasılığı en
    yüksek durum, yeni olma olasılığı en yüksek olanıdır.
    """
    found = {}
    for module_info in pkgutil.iter_modules(states_package.__path__):
        module = importlib.import_module("states." + module_info.name)
        for name, obj in inspect.getmembers(module, inspect.isclass):
            if (issubclass(obj, BaseState) and obj is not BaseState
                    and obj.__module__ == module.__name__):
                found[name] = obj
    return found


def test_every_state_in_the_package_can_be_constructed():
    print("\n5) EVERY STATE IN states/ - NOT ONLY THE COMMANDABLE ONES")
    discovered = _discover_states()
    commandable = {entry["target"].__name__ for entry in TRANSITION_TABLE.values()}

    # 5. bölüme var olma nedenini veren koruma. Komut tablosu bir gün tüm
    # paketi kapsarsa bu kontrol başarısız olur, ve olmalıdır: o gün bu bölüm
    # gereksizleşir ve biri bunu söylemelidir; aynı işi yapan iki test
    # bırakılmamalıdır.
    uncommandable = sorted(set(discovered) - commandable)
    check("the package holds states no command can reach",
          bool(uncommandable), "outside the command table: %s" % uncommandable)

    for name, cls in sorted(discovered.items()):
        reach = "command" if name in commandable else "internal"
        try:
            instance = cls()
            check("%-16s (%s)" % (name, reach), True,
                  "name=%s" % getattr(instance, "name", "?"))
        except Exception as exc:
            check("%-16s (%s)" % (name, reach), False,
                  "%s: %s" % (type(exc).__name__, exc))

    # Komut tablosunun adlandırdığı her durum pakette gerçekten var olmalı.
    # Başka bir yerden sınıf import eden bir tablo girdisi yukarıdaki döngüden
    # kaçardı.
    check("every commandable state was discovered in the package",
          commandable <= set(discovered),
          "missing from states/: %s" % sorted(commandable - set(discovered)))


if __name__ == "__main__":
    test_every_state_can_be_constructed()
    test_router_accepts_takeoff()
    test_router_accepts_align()
    test_invalid_commands_are_rejected()
    test_every_state_in_the_package_can_be_constructed()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
    sys.exit(0 if all(PASS) else 1)
