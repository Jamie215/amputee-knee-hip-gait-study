"""Bench-check tools (gaitimu check) on fake v2 G-line streams with planted faults."""
import numpy as np
import pytest

from gaitimu.cli import main
from gaitimu.io.storage import save_recording
from gaitimu.io.timealign import rigid_lag_s
from gaitimu.sources.legacy_dual_source import LegacyRecordingBuilder

# Shank board mounted turned 90 deg about z relative to the thigh board.
R = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)


def ruler_w(t):
    """Angular velocity (rad/s) of a ruler swung by hand: a few Hz, up to ~400 deg/s."""
    return np.array([6 * np.sin(2 * np.pi * 2.7 * t), 3 * np.sin(2 * np.pi * 1.3 * t + 1),
                     2 * np.cos(2 * np.pi * 0.7 * t)])


def g_lines(n=1500, offset_ms=0.0, clock_jitter_us=200, drop=(), unmatched=(), still=False, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        if i in drop:
            continue
        t = i * 0.02
        wt = (np.zeros(3) if still else ruler_w(t)) + rng.normal(0, 0.02, 3)
        ws = (np.zeros(3) if still else R @ ruler_w(t + offset_ms / 1000)) + rng.normal(0, 0.02, 3)
        tc = 1000 + 20000 * i + int(rng.normal(0, 200))
        tp = 500 + int(20000 * 1.00003 * i) + int(rng.normal(0, clock_jitter_us))
        head = f"G,{i % 65536},{tc},1,0,0,0,0,0,1,{wt[0]:.5f},{wt[1]:.5f},{wt[2]:.5f}"
        if i in unmatched:
            out.append(head + "," + ",".join(["0"] * 11) + ",0")
        else:
            out.append(head + f",{tp},1,0,0,0,0,0,1,{ws[0]:.5f},{ws[1]:.5f},{ws[2]:.5f},15000")
    return out


def build(knee_setup, lines):
    b = LegacyRecordingBuilder(knee_setup)
    b.add_lines(lines)
    return b.build()


@pytest.mark.parametrize("offset_ms", [0.0, 2.0, -5.0, 10.0, 17.0])
def test_rigid_lag_recovers_planted_offset(knee_setup, offset_ms):
    rec = build(knee_setup, g_lines(offset_ms=offset_ms))
    lag = rigid_lag_s(rec.nodes["thigh"].gyr, rec.nodes["shank"].gyr, rec.fs)
    # offset_ms > 0 means the shank sample shows the movement EARLY, i.e. the shank leads.
    assert abs(lag * 1000 - (-offset_ms)) < 0.5


def test_rigid_lag_refuses_still_data(knee_setup):
    rec = build(knee_setup, g_lines(still=True))
    assert np.isnan(rigid_lag_s(rec.nodes["thigh"].gyr, rec.nodes["shank"].gyr, rec.fs))


def run_check(tmp_path, rec, *extra):
    save_recording(rec, tmp_path / "rec")
    return main(["check", str(tmp_path / "rec"), *extra])


def test_check_passes_good_recording(knee_setup, tmp_path, capsys):
    rec = build(knee_setup, g_lines(drop=(100,), unmatched=(700,)))
    assert run_check(tmp_path, rec, "--ruler") == 0
    out = capsys.readouterr().out
    assert "1 lines lost" in out and "99.9 %" in out and out.strip().endswith("PASS")


def test_check_flags_timing_offset(knee_setup, tmp_path, capsys):
    rec = build(knee_setup, g_lines(offset_ms=10.0))
    assert run_check(tmp_path, rec, "--ruler") == 1
    assert "leads thigh by 10.0 ms" in capsys.readouterr().out


def test_check_flags_unmatched_and_lost(knee_setup, tmp_path, capsys):
    rec = build(knee_setup, g_lines(drop=range(200, 260), unmatched=range(500, 540)))
    assert run_check(tmp_path, rec) == 1
    out = capsys.readouterr().out
    assert "!!  60 lines lost" in out and "!!  shank matched in 97.2 %" in out


def test_check_flags_pairing_jitter(knee_setup, tmp_path, capsys):
    rec = build(knee_setup, g_lines(clock_jitter_us=4000))
    assert run_check(tmp_path, rec) == 1
    assert "!!  pairing jitter" in capsys.readouterr().out


def test_record_monitor_clock_starts_at_first_saved_sample(knee_setup, tmp_path, monkeypatch, capsys):
    """The monitor's seconds column must match recording time, not time since the port opened
    (the boards spend ~3 s calibrating before the first data line)."""
    import gaitimu.cli as cli
    import gaitimu.sources.legacy_dual_source as lds

    clock = {"t": 100.0}
    monkeypatch.setattr(cli.time, "monotonic", lambda: clock["t"])

    def fake_port(port, baud):
        clock["t"] += 3.5                       # calibration pause before any data
        yield "# collecting: calibrating, hold still ~3 s\n"
        for ln in g_lines(n=150):
            clock["t"] += 0.02
            yield ln + "\n"

    monkeypatch.setattr(lds, "read_serial_lines", fake_port)
    assert main(["record", "--port", "x", "--setup", str(knee_setup_path()), "--out",
                 str(tmp_path / "r"), "--monitor"]) == 0
    first = [ln for ln in capsys.readouterr().out.splitlines() if "lines/s" in ln][0]
    assert float(first.split("s")[0]) < 1.5      # ~1 s, not ~4.5 s


def knee_setup_path():
    from pathlib import Path
    return Path(__file__).resolve().parents[1] / "configs" / "setups" / "two_node_knee.yaml"
