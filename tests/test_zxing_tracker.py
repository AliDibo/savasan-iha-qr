# tests/test_zxing_tracker.py - zxing dekoderi, QR takibi, çoklu okuma teyidi
# ve 40 m düzeltme tabanı.
#
#     python -m pytest tests/test_zxing_tracker.py -q

from __future__ import annotations

import asyncio
import os
import socket
import struct
import sys
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import logging
logging.disable(logging.CRITICAL)

import cv2
import numpy as np
import qrcode

import config
from qr_decoder import decode_qr
from qr_tracker import QRTracker

W, H = 1920, 1080


# ---------------------------------------------------------------- sahne
def _tile(text="dive_pad", px=400):
    q = qrcode.QRCode(error_correction=qrcode.constants.ERROR_CORRECT_M,
                      box_size=10, border=1)
    q.add_data(text); q.make(fit=True)
    a = np.array(q.make_image(fill_color="black", back_color="white").convert("L"))
    return cv2.resize(a, (px, px), interpolation=cv2.INTER_AREA)


def _ground():
    rng = np.random.default_rng(0)
    g = rng.normal(95, 12, (H, W)).astype(np.float32)
    return np.clip(cv2.GaussianBlur(g, (0, 0), 2.0), 0, 255).astype(np.uint8)


GROUND = _ground()


def _scene(cx, cy, px, text="dive_pad"):
    f = GROUND.copy()
    t = _tile(text, px)
    x, y = int(cx - px / 2), int(cy - px / 2)
    f[y:y + px, x:x + px] = t
    return f


# ---------------------------------------------------------------- dekoder
def test_decoder_reads_and_corners_are_right():
    f = _scene(W / 2, H / 2, 300)
    res = decode_qr(f)
    assert res and res[0][0] == "dive_pad"
    xs = [p[0] for p in res[0][1]]; ys = [p[1] for p in res[0][1]]
    # Köşeler QR'ın KENDİ kenarıdır, dokunun beyaz kenarı (1 modül) hariç:
    # sürüm 1 = 21 modül + 2 kenar -> 300/23 px içeride.
    h = 150 - 300 / 23
    assert abs(min(xs) - (W / 2 - h)) < 4 and abs(max(xs) - (W / 2 + h)) < 4
    assert abs(min(ys) - (H / 2 - h)) < 4 and abs(max(ys) - (H / 2 + h)) < 4


def test_upscale_pass_reads_a_small_qr():
    """Küçük QR: ham geçiş okuyamasa bile büyütülmüş geçiş okumalı."""
    f = _scene(W / 2, H / 2, 64)
    res = decode_qr(f)
    assert res and res[0][0] == "dive_pad"
    # Köşeler GİRİŞ koordinatlarında olmalı (büyütme geri alınmış).
    xs = [p[0] for p in res[0][1]]
    assert abs(np.mean(xs) - W / 2) < 6


# ---------------------------------------------------------------- takip
def _quad(cx, cy, s):
    h = s / 2
    return [[cx - h, cy - h], [cx + h, cy - h], [cx + h, cy + h], [cx - h, cy + h]]


def test_tracker_follows_a_moving_qr():
    tr = QRTracker()
    tr.on_decode(_scene(900, 500, 200), _quad(900, 500, 200), now=0.0)
    q = tr.track(_scene(915, 508, 200), now=0.03)
    assert q is not None
    c = np.mean(np.array(q, float), axis=0)
    assert abs(c[0] - 915) < 3 and abs(c[1] - 508) < 3


def test_tracker_drops_when_too_old():
    tr = QRTracker()
    tr.on_decode(_scene(900, 500, 200), _quad(900, 500, 200), now=0.0)
    assert tr.track(_scene(905, 500, 200), now=config.QR_TRACK_MAX_AGE_S + 0.01) is None
    assert tr.last_fail == "age" and not tr.active


def test_tracker_drops_when_qr_vanishes():
    """QR kadrajdan çıkınca (yalnız zemin) takip YANLIŞ bir şeye kilitlenmemeli."""
    tr = QRTracker()
    tr.on_decode(_scene(900, 500, 200), _quad(900, 500, 200), now=0.0)
    assert tr.track(GROUND.copy(), now=0.03) is None
    assert not tr.active


def test_tracker_drops_on_a_jump():
    tr = QRTracker()
    tr.on_decode(_scene(700, 500, 200), _quad(700, 500, 200), now=0.0)
    assert tr.track(_scene(1300, 500, 200), now=0.03) is None


# ---------------------------------------------------------------- en taze kare
def test_latest_frame_skips_queued_frames():
    from processes.perception import PerceptionProcess
    a, b = socket.socketpair()
    try:
        hdr = struct.calcsize(">L")
        for payload in (b"F2", b"F3", b"F4"):
            a.sendall(struct.pack(">L", len(payload)) + payload)
        a.sendall(struct.pack(">L", 10) + b"half")      # yarım kare
        time.sleep(0.05)
        p = PerceptionProcess.__new__(PerceptionProcess)
        frame, rest, skipped = p._latest_frame(b, b"F1", b"", hdr)
        assert frame == b"F4" and skipped == 3
        assert rest == struct.pack(">L", 10) + b"half"   # yarım kare tamponda kalır
    finally:
        a.close(); b.close()


# ---------------------------------------------------------------- dalış
class _Tel:
    rel_alt_m = 60.0
    pitch_deg = -55.0
    vel_north_m_s = 20.0
    vel_east_m_s = 0.0
    vel_down_m_s = 25.0
    latitude_deg = None          # GPS yok: yalnızca QR katmanı ölçülsün
    longitude_deg = None
    heading_deg = None
    position_update_time = None


class _Veh:
    def __init__(self):
        self.last = None

    async def set_attitude(self, roll_deg, pitch_deg, yaw_rate_deg_s, thrust):
        self.last = (roll_deg, pitch_deg)


class _Mission:
    def __init__(self, alt=60.0):
        tel = _Tel(); tel.rel_alt_m = alt
        self.telemetry = type("S", (), {"get": staticmethod(lambda: tel)})()
        self.tel = tel
        self.vehicle = _Veh()
        self.qr_result = None
        self.qr_reads = deque()
        self.qr_dive_report = None
        self.changed = None

    async def _change_state(self, s):
        self.changed = s.name


class _NullLive:
    def start(self): pass
    def stop(self): pass
    def update(self, *_): pass


def _dive():
    from states.dive_state import DiveState
    d = DiveState()
    d._entry_time = time.monotonic() - 1.0
    d._entry_wall = time.time() - 1.0
    d._entry_alt_m = 120.0
    d._live = _NullLive()
    return d


def _msg(text="dive_pad", ex=0.5, decoded=True, in_av=True, dt=0.0):
    return {"type": "qr", "data": text, "error": [ex, 0.0], "box": [0, 0, 1, 1],
            "in_av": in_av, "decoded": decoded, "t": time.monotonic() - dt}


def _run(coro):
    return asyncio.new_event_loop().run_until_complete(coro)


def test_track_message_steers_above_40m():
    m = _Mission(alt=60.0); m.qr_result = _msg(decoded=False)
    _run(_dive().update(m))
    assert m.vehicle.last[0] > 0.5            # sağa yatış


def test_track_message_ignored_below_track_min_alt():
    m = _Mission(alt=config.QR_TRACK_MIN_ALT_M - 1.0); m.qr_result = _msg(decoded=False)
    _run(_dive().update(m))
    assert m.vehicle.last[0] == config.DIVE_ROLL_DEG


def test_no_correction_at_all_below_40m():
    """40 m altında GERÇEK bir okuma bile dümene girmez."""
    m = _Mission(alt=config.QRDIVE_CORRECTION_MIN_ALT_M - 0.5)
    m.qr_result = _msg(ex=0.9, decoded=True)
    _run(_dive().update(m))
    assert m.vehicle.last == (config.DIVE_ROLL_DEG, config.DIVE_PITCH_DEG)


def test_track_message_never_counts_as_a_read():
    m = _Mission(alt=60.0)
    m.qr_result = _msg(decoded=False)
    m.qr_reads.append(_msg(decoded=False))
    d = _dive(); _run(d.update(m))
    assert d._qr_detection is None and d._qr_detect_count == 0


def test_all_reads_in_one_tick_are_counted_and_confirmed():
    m = _Mission(alt=60.0)
    for i in range(3):
        m.qr_reads.append(_msg(dt=0.03 * (3 - i)))
    d = _dive(); _run(d.update(m))
    assert d._qr_detect_count == 3
    # Aynı okumalar ikinci tikte TEKRAR sayılmamalı.
    _run(d.update(m))
    assert d._qr_detect_count == 3
    m.tel.rel_alt_m = config.QRDIVE_QR_CONTINUE_ALTITUDE_M - 1.0
    _run(d.update(m))
    assert m.changed == "PULL_UP"
    report = m.qr_dive_report
    assert report["qr_text"] == "dive_pad" and report["qr_confirmed"] is True
    assert report["qr_votes"] == {"dive_pad": 3}


def test_single_read_is_still_sent_but_not_confirmed():
    m = _Mission(alt=config.QRDIVE_QR_CONTINUE_ALTITUDE_M - 1.0)
    m.qr_reads.append(_msg())
    _run(_dive().update(m))
    assert m.qr_dive_report["qr_text"] == "dive_pad"
    assert m.qr_dive_report["qr_confirmed"] is False


def test_conflict_sends_the_majority_text():
    m = _Mission(alt=config.QRDIVE_QR_CONTINUE_ALTITUDE_M - 1.0)
    for text, dt in (("A", 0.05), ("B", 0.04), ("B", 0.03)):
        m.qr_reads.append(_msg(text=text, dt=dt))
    _run(_dive().update(m))
    report = m.qr_dive_report
    assert report["qr_text"] == "B" and report["qr_confirmed"] is False
    assert report["qr_votes"] == {"A": 1, "B": 2}


def test_reads_outside_the_target_area_are_not_counted():
    m = _Mission(alt=60.0)
    m.qr_reads.append(_msg(in_av=False))
    d = _dive(); _run(d.update(m))
    assert d._qr_detection is None


def test_floor_ordering():
    assert config.QRDIVE_CORRECTION_MIN_ALT_M > config.QRDIVE_QR_CONTINUE_ALTITUDE_M
    assert config.QR_TRACK_MIN_ALT_M >= config.QRDIVE_CORRECTION_MIN_ALT_M
