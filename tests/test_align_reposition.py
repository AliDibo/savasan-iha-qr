# tests/test_align_reposition.py - pull-up sonrası tekrar dalış.
#
# SORUN: pull-up hedefin yanında ~50 m'de biter; HOLD orada tur atar ve
# hedefin etrafında dönerken hizalama hiç tamamlanmaz. AlignState artık önce
# dalışa uygun bir noktaya (uzak + yüksek) gidiyor.

from __future__ import annotations

import asyncio
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import config
from utils.geo_utils import distance_m, point_from_bearing


class _Tel:
    def __init__(self, dist_m, alt_m, bearing_from_target=270.0):
        self.latitude_deg, self.longitude_deg = point_from_bearing(
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
            bearing_from_target, dist_m)
        self.rel_alt_m = alt_m
        self.vel_north_m_s = 0.0
        self.vel_east_m_s = 20.0


class _Veh:
    def __init__(self):
        self.goto = None

    async def goto_location_rel(self, lat, lon, alt):
        self.goto = (lat, lon, alt)


class _Mission:
    def __init__(self, tel):
        self.tel = tel
        self.telemetry = type("S", (), {"get": lambda _s: self.tel})()
        self.vehicle = _Veh()
        self.changed = None

    async def _change_state(self, s):
        self.changed = s.name


class _NullLive:
    def start(self): pass
    def stop(self): pass
    def update(self, *_): pass


def _align():
    from states.align_state import AlignState
    a = AlignState()
    a._live = _NullLive()
    return a


def _run(c):
    return asyncio.new_event_loop().run_until_complete(c)


def test_first_align_after_takeoff_is_unchanged():
    """Kalkıştan sonra: hedef ~500 m, 120 m -> yeniden konumlanma YOK."""
    m = _Mission(_Tel(500.0, 119.9))
    a = _align(); _run(a.on_enter(m))
    assert m.vehicle.goto is None and not a._repositioning


def test_after_pull_up_near_and_low_it_repositions():
    m = _Mission(_Tel(60.0, 50.0, bearing_from_target=90.0))
    a = _align(); _run(a.on_enter(m))
    assert a._repositioning
    lat, lon, alt = m.vehicle.goto
    assert alt == config.APPROACH_SAFE_ALTITUDE_M
    d = distance_m(lat, lon, config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG)
    assert abs(d - config.ALIGN_REPOSITION_DISTANCE_M) < 1.0
    # Uçağın BULUNDUĞU tarafta (doğu): hedefin üstünden geri geçmez.
    assert lon > config.TARGET_LONGITUDE_DEG


def test_far_but_low_also_repositions():
    m = _Mission(_Tel(500.0, 60.0))
    a = _align(); _run(a.on_enter(m))
    assert a._repositioning


def test_no_alignment_counting_while_repositioning_then_resumes():
    m = _Mission(_Tel(60.0, 50.0))
    a = _align(); _run(a.on_enter(m))
    # Hedefe dönük uçsa bile yeniden konumlanırken sayılmaz.
    for _ in range(10):
        _run(a.update(m))
    assert a._ready_count == 0 and m.changed is None
    # Yeterince uzak ve yüksek -> hizalamaya geçer.
    m.tel = _Tel(config.ALIGN_MIN_START_DISTANCE_M + 10, 118.0)
    _run(a.update(m))
    assert not a._repositioning


def test_reposition_point_satisfies_the_start_conditions():
    assert config.ALIGN_REPOSITION_DISTANCE_M > config.ALIGN_MIN_START_DISTANCE_M
    assert config.ALIGN_MIN_START_DISTANCE_M > config.APPROACH_DIVE_ARM_DISTANCE_M
    assert (config.APPROACH_SAFE_ALTITUDE_M - config.ALIGN_ALT_TOLERANCE_M
            >= config.DIVE_MIN_ENTRY_ALTITUDE_M)
