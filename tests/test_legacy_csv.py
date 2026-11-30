import numpy as np
import pandas as pd

from gaitimu.model.setup import Joint, Segment, Setup
from gaitimu.pipeline import process
from gaitimu.quat import q_from_axis_angle, q_mul
from gaitimu.sources.legacy_csv import load_legacy_csv


def test_old_gui_csv_reprocesses_with_legacy_method(tmp_path):
    """A synthetic file in the old knee_gui.py format: zeroing, sweep, then a 40 deg bend."""
    fs = 50
    t = np.arange(0, 14, 1 / fs)
    phase = np.where(t < 2, "zeroing", np.where(t < 8, "sweep", "running"))
    knee = np.where(t < 2, 0, np.where(t < 8, 45 * np.sin(np.pi * (t - 2) / 6), 40.0))
    B_t = q_from_axis_angle(np.array([0.4, -0.6, 0.7]), np.radians(50))
    B_s = q_from_axis_angle(np.array([-0.3, 0.8, 0.2]), np.radians(80))
    qt = np.tile(B_t, (len(t), 1))
    qs = q_mul(q_from_axis_angle(np.array([0, 1.0, 0]), np.radians(knee)), B_s)
    df = pd.DataFrame({"t_session_s": t, "t_thigh_us": (t * 1e6).astype(int), "phase": phase,
                       "status": "valid", "knee_angle_deg": -knee})
    for seg, q in (("thigh", qt), ("shank", qs)):
        for i, c in enumerate("wxyz"):
            df[f"{seg}_q{c}"] = q[:, i]
    path = tmp_path / "knee_test.csv"
    df.to_csv(path, index=False)

    rec = load_legacy_csv(path)
    assert rec.nodes["shank"].gyr is None
    setup = Setup("old", [Segment("thigh", "thigh"), Segment("shank", "shank")],
                  [Joint("knee", "thigh", "shank")])
    res = process(rec, setup)
    ang = res.angles["knee_legacy_deg"].to_numpy()
    assert np.allclose(np.abs(ang[t > 9]), 40.0, atol=0.5)
    assert any("legacy" in n for n in res.notes)
