"""Dalış sonu QR okuma raporu: sayım, hedef alan içi/dışı ve doğruluk."""
import json
import os
import sys
import time
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
from states.dive_state import DiveState  # noqa: E402


def _dive(reads, monkeypatch, tmp_path, expected="dive_pad"):
    monkeypatch.setattr(config, "QRDIVE_QR_EXPECTED_TEXT", expected)
    path = tmp_path / "qr.jsonl"
    monkeypatch.setattr(config, "QR_READ_REPORT_PATH", str(path))
    d = DiveState()
    d._entry_time = time.monotonic() - 5
    d._entry_wall = time.time()
    d._entry_alt_m = 118.0
    mission = SimpleNamespace(qr_reads=[], qr_dive_report=None)
    for i, (text, in_av, alt) in enumerate(reads):
        mission.qr_reads.append({"data": text, "in_av": in_av, "decoded": True,
                                 "t": d._entry_time + 0.1 * (i + 1)})
        d._collect_reads(mission, SimpleNamespace(rel_alt_m=alt), None)
    if d._qr_detection is not None:
        d._finalize_report(mission)
    rep = d._read_report(mission)
    saved = json.loads(path.read_text(encoding="utf-8").strip())
    assert saved["result"] == rep["result"]
    return rep


def test_correct_read_is_counted(monkeypatch, tmp_path):
    rep = _dive([("dive_pad", False, 60.0), ("dive_pad", True, 55.0),
                 ("dive_pad", True, 50.0)], monkeypatch, tmp_path)
    assert rep["result"] == "DOGRU OKUNDU"
    assert rep["correct"] is True
    assert rep["reads_in_av"] == 2 and rep["reads_out_av"] == 1
    assert rep["texts"]["dive_pad"]["alt_max"] == 60.0


def test_wrong_text_is_flagged(monkeypatch, tmp_path):
    rep = _dive([("baska", True, 55.0)], monkeypatch, tmp_path)
    assert rep["result"] == "YANLIS OKUNDU" and rep["correct"] is False


def test_no_read(monkeypatch, tmp_path):
    rep = _dive([], monkeypatch, tmp_path)
    assert rep["result"] == "OKUNAMADI" and rep["sent_text"] is None


def test_only_outside_target_area(monkeypatch, tmp_path):
    rep = _dive([("dive_pad", False, 55.0)], monkeypatch, tmp_path)
    assert rep["sent_text"] is None and rep["reads_out_av"] == 1
    assert "DISINDA" in rep["result"]


def test_unknown_expected_text(monkeypatch, tmp_path):
    rep = _dive([("dive_pad", True, 55.0)], monkeypatch, tmp_path, expected="")
    assert rep["correct"] is None and "bilinmiyor" in rep["result"]
