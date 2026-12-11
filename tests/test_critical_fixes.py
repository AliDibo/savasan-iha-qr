#!/usr/bin/env python3
"""Bu kopyadaki altı kritik düzeltme için gerileme testleri.

Her test sabitlediği hatanın adını verir:

  1. bir durumun update()'inden kaçan bir istisna görev sürecini öldürüyordu
  2. takılan bir konum akışı rel_alt_m'yi donduruyordu ve dalış hiç pull-up yapmıyordu
  3. dalış zaman aşımı (20 s) çarpmadan önce tetiklenemiyordu ve RTL'e gidiyordu
  4. ABORT `mission.running`'i ayarlıyordu, döngü ise `mission._running`'i okuyor
  5. main.py put_nowait'i kuyruğu yerine Process üzerinde çağırıyordu
  6. `_offboard_active` hiç temizlenmiyordu, bu yüzden ikinci dalış hiç devreye girmiyordu
"""
import ast
import asyncio
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
from telemetry import TelemetryData, TelemetryStore  # noqa: E402


def run(coro):
    # Takımın geri kalanıyla aynı yardımcı. asyncio.run() DEĞİL: o, döngüyü
    # kapatır ve ayarını kaldırır; oturumda asyncio.get_event_loop() çağıran her
    # sonraki test de kendisiyle ilgisi olmayan bir nedenle başarısız olur.
    return asyncio.get_event_loop().run_until_complete(coro)


class _NullLive:
    def start(self): pass

    def stop(self): pass

    def update(self, *a): pass


class _Q:
    def __init__(self):
        self.items = []

    def put_nowait(self, x):
        self.items.append(x)

    def get_nowait(self):
        raise Exception("empty")


class _FakeVehicle:
    def __init__(self):
        self.attitudes = []
        self.rtl_calls = 0

    async def set_attitude(self, **kw):
        self.attitudes.append(kw)

    async def rtl(self):
        self.rtl_calls += 1


class _FakeMission:
    def __init__(self, tel):
        self.telemetry = type("S", (), {"get": staticmethod(lambda: tel)})()
        self.vehicle = _FakeVehicle()
        self.perception_command_queue = _Q()
        self.qr_result = None
        self.qr_dive_report = None
        self.changed = []

    async def _change_state(self, state):
        self.changed.append(state.name)


def _diving_tel(position_age_s: float) -> TelemetryData:
    now = time.monotonic()
    return TelemetryData(
        latitude_deg=config.TARGET_LATITUDE_DEG,
        longitude_deg=config.TARGET_LONGITUDE_DEG - 0.001,
        rel_alt_m=80.0, heading_deg=90.0,
        last_update_time=now,                       # diğer akışlar hâlâ canlı
        position_update_time=now - position_age_s,
    )


def _dive_state(elapsed_s: float = 1.0):
    from states.dive_state import DiveState
    state = DiveState()
    state._live = _NullLive()
    state._entry_time = time.monotonic() - elapsed_s
    return state


# ---------------------------------------------------------------- 2 ---
def test_position_timestamp_is_per_stream():
    store = TelemetryStore()
    store.update_position(1.0, 2.0, 500.0, 100.0)
    first = store.get().position_update_time
    assert first > 0.0
    time.sleep(0.02)
    store.update_attitude(0.0, 0.0, 0.0)        # FARKLI bir akış
    tel = store.get()
    assert tel.position_update_time == first, "attitude refreshed the position age"
    assert tel.last_update_time > first
    assert TelemetryData().position_age_s == float("inf")


def test_dive_pulls_up_on_stale_position():
    mission = _FakeMission(_diving_tel(config.DIVE_MAX_POSITION_AGE_S + 0.5))
    run(_dive_state().update(mission))
    assert mission.changed == ["PULL_UP"], mission.changed
    assert mission.vehicle.attitudes == [], "kept commanding a dive on a frozen altitude"


def test_dive_continues_on_fresh_position():
    mission = _FakeMission(_diving_tel(0.0))
    run(_dive_state().update(mission))
    assert mission.changed == [], mission.changed
    assert len(mission.vehicle.attitudes) == 1
    assert mission.vehicle.attitudes[0]["pitch_deg"] < 0


# ---------------------------------------------------------------- 3 ---
def test_dive_timeout_fires_before_the_ground_and_pulls_up():
    # ~32 m/s'de 120 m yere 4 s'den kısa; 20 s asla tetiklenemezdi.
    assert config.DIVE_MAX_DURATION_S <= 10.0
    mission = _FakeMission(_diving_tel(0.0))
    run(_dive_state(config.DIVE_MAX_DURATION_S + 0.5).update(mission))
    assert mission.changed == ["PULL_UP"], mission.changed


def test_emergency_exit_keeps_a_qr_that_was_read():
    mission = _FakeMission(_diving_tel(config.DIVE_MAX_POSITION_AGE_S + 0.5))
    state = _dive_state()
    state._qr_detection = {"qr_text": "x"}
    state._qr_detect_count = 3
    run(state.update(mission))
    assert mission.qr_dive_report is not None
    assert mission.qr_dive_report["qr_frames"] == 3
    assert "dive_end_wall" in mission.qr_dive_report


def test_pull_up_gives_up_on_a_frozen_altitude():
    from states.pull_up_state import PullUpState
    tel = TelemetryData(rel_alt_m=20.0)          # güvenli irtifaya hiç ulaşmaz
    mission = _FakeMission(tel)
    state = PullUpState()
    state._live = _NullLive()
    state._entry_time = time.monotonic() - (config.PULL_UP_MAX_DURATION_S + 1.0)
    run(state.update(mission))
    assert mission.changed == ["ABORT"], mission.changed


# ------------------------------------------------------------ 1 + 4 ---
def _controller(vehicle):
    from processes.mission_controller import MissionController
    from utils.command_router import CommandRouter
    mc = MissionController(
        vehicle=vehicle, telemetry=TelemetryStore(),
        comm_command_queue=_Q(), comm_status_queue=_Q(),
        perception_command_queue=_Q(), perception_result_queue=_Q(),
    )
    from states.idle_state import IdleState
    mc._router = CommandRouter()
    mc._state = IdleState()
    mc._running = True
    return mc


def test_exception_in_update_becomes_abort_not_a_dead_process():
    from states.base_state import BaseState

    class Exploding(BaseState):
        name = "EXPLODING"

        async def update(self, mission):
            raise RuntimeError("boom")

    vehicle = _FakeVehicle()
    mc = _controller(vehicle)
    mc._state = Exploding()
    # Kendi kendine dönmeli: istisna sınırlanır, ABORT RTL komutu verir ve
    # _running'i temizler. Düzeltmeden önce bu RuntimeError fırlatıyordu.
    run(asyncio.wait_for(mc._run_fsm(), timeout=5.0))
    assert mc._state.name == "ABORT"
    assert vehicle.rtl_calls == 1
    assert mc._running is False


def test_abort_stops_the_loop():
    from states.abort_state import AbortState
    vehicle = _FakeVehicle()
    mc = _controller(vehicle)
    run(mc._change_state(AbortState()))
    assert mc._running is False, "ABORT did not clear the flag the loop reads"
    assert vehicle.rtl_calls == 1


# ---------------------------------------------------------------- 5 ---
def test_main_sends_kill_to_the_queue_not_the_process():
    source = open(os.path.join(ROOT, "main.py"), encoding="utf-8").read()
    receivers = [
        node.func.value.id
        for node in ast.walk(ast.parse(source))
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "put_nowait"
        and isinstance(node.func.value, ast.Name)
    ]
    assert receivers == ["perception_command_queue"], receivers


# ---------------------------------------------------------------- 6 ---
def test_offboard_restarts_after_leaving_it():
    from vehicle import Vehicle

    calls = {"start": 0, "set": 0}

    class _Offboard:
        async def set_attitude(self, attitude):
            calls["set"] += 1

        async def start(self):
            calls["start"] += 1

    class _Action:
        async def hold(self): pass

        async def return_to_launch(self): pass

        async def goto_location(self, *a): pass

    v = Vehicle.__new__(Vehicle)                # bir MAVSDK System() olmadan
    v._telemetry_store = TelemetryStore()
    v._offboard_active = False
    v._system = type("Sys", (), {"offboard": _Offboard(), "action": _Action()})()

    async def scenario():
        await v.set_attitude(0.0, -55.0, 0.0, 0.0)     # ilk dalış
        await v.set_attitude(0.0, -55.0, 0.0, 0.0)
        assert calls["start"] == 1, "offboard restarted on every tick"
        await v.hold()                                  # pull-up -> HOLD
        await v.goto_location(0.0, 0.0, 0.0)            # tekrar yaklaşma
        await v.set_attitude(0.0, -55.0, 0.0, 0.0)     # ikinci dalış
        assert calls["start"] == 2, "second dive never re-entered offboard"

    run(scenario())


if __name__ == "__main__":
    import pytest
    sys.exit(pytest.main([__file__, "-q"]))
