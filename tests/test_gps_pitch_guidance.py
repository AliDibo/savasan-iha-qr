"""Dalışta GPS dikey yönlendirme: görüş açısı ile gerçek burun açısı farkı."""
import math
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config  # noqa: E402
from states.dive_state import DiveState  # noqa: E402


import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _gps_pitch_on(monkeypatch):
    # Özellik config'te kapalı olabilir; buradaki testler mantığını ölçer.
    monkeypatch.setattr(config, "QRDIVE_GPS_PITCH_GUIDANCE", True)


def _tel(alt, pitch):
    return SimpleNamespace(rel_alt_m=alt, pitch_deg=pitch)


def test_target_above_nose_shallows_the_dive():
    # erken tetik: görüş 40 derece, burun -48 -> hedef burnun ÜSTÜNDE
    d = 60 / math.tan(math.radians(40))
    cmd, err = DiveState()._gps_pitch(_tel(60, -48), d)
    assert err < 0 and cmd > config.DIVE_PITCH_DEG


def test_target_below_nose_steepens_within_band():
    # ölçülen kötü durum: görüş 49, burun -40.5
    d = 49 / math.tan(math.radians(49))
    cmd, err = DiveState()._gps_pitch(_tel(49, -40.5), d)
    assert err > 0
    assert cmd >= config.DIVE_PITCH_DEG - config.QRDIVE_QR_MAX_PITCH_DELTA_DEG
    assert cmd < config.DIVE_PITCH_DEG


def test_disabled_or_missing_data(monkeypatch):
    s = DiveState()
    assert s._gps_pitch(SimpleNamespace(rel_alt_m=60), 50) == (None, None)
    assert s._gps_pitch(_tel(float("nan"), -45), 50) == (None, None)
    monkeypatch.setattr(config, "QRDIVE_GPS_PITCH_GUIDANCE", False)
    assert s._gps_pitch(_tel(60, -45), 50) == (None, None)


# ----------------------------------------------------------------------
# Kesin burun-aşağı sınırı: hiçbir katman DIVE_MAX_NOSE_DOWN_DEG'i aşamaz.
# ----------------------------------------------------------------------
import asyncio  # noqa: E402
import time  # noqa: E402


class _Veh:
    last = None

    async def set_attitude(self, roll_deg, pitch_deg, yaw_rate_deg_s, thrust):
        self.last = (roll_deg, pitch_deg)


class _Live:
    def start(self): pass
    def stop(self): pass
    def update(self, *_): pass


def _mission(alt, pitch, qr=None):
    tel = SimpleNamespace(rel_alt_m=alt, pitch_deg=pitch, latitude_deg=0.0,
                          longitude_deg=0.0, heading_deg=0.0,
                          vel_north_m_s=0.0, vel_east_m_s=0.0, vel_down_m_s=20.0)
    m = SimpleNamespace(telemetry=SimpleNamespace(get=lambda: tel), vehicle=_Veh(),
                        qr_result=qr, qr_dive_report=None)
    return m


def _update(m):
    d = DiveState()
    d._entry_time = time.monotonic() - 1.0
    d._entry_alt_m = 120.0
    d._live = _Live()
    asyncio.new_event_loop().run_until_complete(d.update(m))
    return m.vehicle.last[1]


def test_qr_far_below_nose_never_exceeds_the_nose_down_limit():
    qr = {"data": "dive_pad", "error": [0.0, 1.0], "box": [0, 0, 1, 1],
          "in_av": False, "decoded": True, "t": time.monotonic()}
    pitch = _update(_mission(60.0, -45.0, qr))
    assert pitch >= -config.DIVE_MAX_NOSE_DOWN_DEG - 1e-9, pitch


def test_gps_pitch_far_below_nose_never_exceeds_the_nose_down_limit(monkeypatch):
    monkeypatch.setattr(config, "QRDIVE_GPS_PITCH_GUIDANCE", True)
    monkeypatch.setattr(config, "TARGET_LATITUDE_DEG", 0.0005)   # ~55 m kuzey
    monkeypatch.setattr(config, "TARGET_LONGITUDE_DEG", 0.0)
    pitch = _update(_mission(90.0, -30.0))     # görüş ~58, burun -30
    assert pitch >= -config.DIVE_MAX_NOSE_DOWN_DEG - 1e-9, pitch


def test_qr_above_nose_still_shallows_the_dive():
    qr = {"data": "dive_pad", "error": [0.0, -0.8], "box": [0, 0, 1, 1],
          "in_av": True, "decoded": True, "t": time.monotonic()}
    pitch = _update(_mission(60.0, -52.0, qr))
    assert pitch > config.DIVE_PITCH_DEG, pitch
