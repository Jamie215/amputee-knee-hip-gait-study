import numpy as np

from gaitimu.sources.legacy_dual_source import LegacyRecordingBuilder, parse_line

D_LINE = "D,1000,1,0,0,0,0.1,0.0,0.98,2000,1,0,0,0,-0.2,0.0,0.97,300"
G_LINE = ("G,5,1000,1,0,0,0,0.1,0.0,0.98,0.01,0.02,0.03,"
          "777,1,0,0,0,-0.2,0.0,0.97,-0.01,0.0,0.5,14800")


def test_parse_d_line():
    s = parse_line(D_LINE)
    assert s.kind == "D" and s.gyr_c is None and s.periph_valid
    assert np.allclose(s.acc_p_g, [-0.2, 0.0, 0.97]) and s.link_us == 300


def test_parse_g_line():
    s = parse_line(G_LINE)
    assert s.kind == "G" and s.seq == 5 and s.t_periph_us == 777
    assert np.allclose(s.gyr_c, [0.01, 0.02, 0.03]) and np.allclose(s.gyr_p, [-0.01, 0, 0.5])
    assert s.link_us == 14800


def test_unmatched_shank_is_invalid():
    line = "G,6,21000,1,0,0,0,0.1,0,0.98,0,0,0," + ",".join(["0"] * 11) + ",0"
    assert not parse_line(line).periph_valid


def test_rejects_junk():
    for line in ("# CDIAG up_ms=1", "", "X,1,2", "G,1,2,3", "D,a,b"):
        assert parse_line(line) is None


def test_builder_maps_segments_and_units(knee_setup):
    b = LegacyRecordingBuilder(knee_setup)
    b.add_lines(["# CENTRAL fw: test\n"] + [
        f"G,{i},{1000 + 20000 * i},1,0,0,0,0,0,1,0,0,0.1,{500 + 20000 * i},1,0,0,0,0,0,1,0,0,0.2,15000"
        for i in range(50)])
    rec = b.build()
    assert set(rec.nodes) == {"thigh", "shank"}
    assert np.allclose(rec.nodes["thigh"].acc[:, 2], 9.80665)
    assert np.allclose(rec.nodes["shank"].gyr[:, 2], 0.2)
    assert np.allclose(np.diff(rec.t), 0.02)
    assert rec.meta["line_format"] == "G" and b.comments
    assert rec.seq[-1] == 49
