import numpy as np

from gaitimu.io.gaps import SampleGate, fill_short_gaps, gap_report, seq_missing
from gaitimu.io.storage import load_recording, save_recording
from gaitimu.io.timealign import check_pairing, peak_error_from_offset, resample, unwrap_clock


def test_sample_gate_ported_behaviour():
    h = SampleGate(max_fill=3)
    assert h.process(True, 10.0) == (10.0, "valid")
    for _ in range(3):
        assert h.process(False, None) == (10.0, "filled")
    assert h.process(False, None) == (None, "missing")
    assert h.process(True, 20.0) == (20.0, "valid")
    assert SampleGate().process(False, None) == (None, "missing")


def test_fill_short_gaps():
    x = np.arange(10.0)
    valid = np.ones(10, bool)
    valid[3:5] = False      # short gap -> linear fill
    valid[7:10] = False     # trailing gap -> hold
    y, filled = fill_short_gaps(x, valid, max_fill=3)
    assert np.allclose(y[3:5], [3, 4]) and filled[3:5].all()
    assert np.allclose(y[7:], 6.0)
    r = gap_report(valid)
    assert r.longest_gap == 3 and r.n_valid == 5


def test_seq_missing():
    assert seq_missing(np.array([1, 2, 5, 6, 65535 % 65536])) == 2 + 65528


def test_unwrap_clock():
    t = np.array([4294967000, 4294967200, 100, 300], dtype=np.int64)
    s = unwrap_clock(t)
    assert np.allclose(np.diff(s) * 1e6, [200, 196, 200])


def test_pairing_check_detects_jitter():
    t = np.arange(0, 60, 0.02)
    ok = check_pairing(t, 5.0 + t * (1 + 30e-6) + 0.0005)
    assert ok.ok and abs(ok.drift_ppm - 30) < 1
    bad = check_pairing(t, t + np.random.default_rng(0).uniform(0, 0.02, len(t)))
    assert not bad.ok


def test_resample_and_peak_error():
    t = np.linspace(0, 1, 11)
    y = resample(t, np.column_stack([t, 2 * t]), np.array([0.25, 2.0]))
    assert np.allclose(y[0], [0.25, 0.5]) and np.isnan(y[1]).all()
    assert abs(peak_error_from_offset(350, 20) - 7.0) < 1e-9


def test_storage_roundtrip(knee_sim, tmp_path):
    rec, _ = knee_sim
    out = save_recording(rec, tmp_path / "rec")
    back = load_recording(out)
    assert len(back) == len(rec) and set(back.nodes) == set(rec.nodes)
    assert np.allclose(back.nodes["shank"].gyr, rec.nodes["shank"].gyr, rtol=1e-5, atol=1e-6)
    assert [e.kind for e in back.events] == [e.kind for e in rec.events]
    assert back.events[1].data == rec.events[1].data
