import numpy as np
import pytest

from gaitimu.estimation.inclination import (average_gravity, estimate_forward, legacy_knee_angle,
                                            sagittal_inclination)
from gaitimu.pipeline import process
from gaitimu.quat import gravity_in_board, q_from_axis_angle, q_mul
from gaitimu.sources.simulator import Protocol, SimConfig, simulate


def _rmse(a, b, m):
    return float(np.sqrt(np.mean((a[m] - b[m]) ** 2)))


def test_existing_hardware_knee_50hz(knee_sim, knee_setup):
    rec, tr = knee_sim
    res = process(rec, knee_setup)
    m = rec.t > 5
    assert _rmse(res.angles["knee_flex_deg"].to_numpy(), tr.joint_angles_deg["knee"]["flex"], m) < 3.0
    assert res.joints["knee"].zero["anatomical"]


def test_hip_and_knee_chain(hip_knee_sim, hip_knee_setup):
    rec, tr = hip_knee_sim
    res = process(rec, hip_knee_setup)
    m = rec.t > 5
    for j in ("hip", "knee"):
        e = _rmse(res.angles[f"{j}_flex_deg"].to_numpy(), tr.joint_angles_deg[j]["flex"], m)
        assert e < 2.0, (j, e)
    pt = tr.pelvis_tilt_deg - tr.pelvis_tilt_deg[rec.window(1, 4)].mean()
    assert _rmse(res.angles["pelvis_tilt_change_deg"].to_numpy(), pt, m) < 2.5


def test_anatomical_offset_applied_exactly(knee_sim, knee_setup):
    rec, _ = knee_sim
    base = process(rec, knee_setup).angles["knee_flex_deg"].to_numpy()
    ref = [e for e in rec.events if e.kind == "reference"][0]
    old = ref.data["knee"]
    ref.data["knee"] = old + 10.0
    try:
        shifted = process(rec, knee_setup).angles["knee_flex_deg"].to_numpy()
    finally:
        ref.data["knee"] = old
    assert np.allclose(shifted - base, 10.0, atol=1e-6)


def test_side_lying_breaks_legacy_not_new_method(knee_setup):
    rec, tr = simulate(knee_setup, Protocol(walk_s=20, body_roll_deg=90), SimConfig(fs=50, seed=5))
    res = process(rec, knee_setup)
    m = rec.t > 5
    truth = tr.joint_angles_deg["knee"]["flex"]
    assert _rmse(res.angles["knee_flex_deg"].to_numpy(), truth, m) < 3.0
    assert _rmse(res.angles["knee_legacy_deg"].to_numpy(), truth, m) > 20.0


def test_unsynchronised_boards_cost_accuracy(knee_setup):
    """20 ms between the two boards' samples (old firmware) vs triggered sampling."""
    errs = {}
    for off in (0.0, 0.02):
        rec, tr = simulate(knee_setup, Protocol(walk_s=20), SimConfig(fs=50, seed=6, sample_offset_s={"shank": off}))
        res = process(rec, knee_setup)
        e = np.abs(res.angles["knee_flex_deg"].to_numpy() - tr.joint_angles_deg["knee"]["flex"])
        errs[off] = np.percentile(e[rec.window(28, 48)], 99)
    assert errs[0.02] > errs[0.0] + 2.0, errs


def test_legacy_method_ported_cases():
    """Old self-test: placement- and yaw-independent gravity angle (legacy cross-check)."""
    def bq(psi, p, B):
        return q_mul(q_from_axis_angle(np.array([0, 0, 1.0]), psi), q_mul(q_from_axis_angle(np.array([0, 1.0, 0]), p), B))
    B_t = q_from_axis_angle(np.array([0.4, -0.6, 0.7]), np.radians(50))
    B_s = q_from_axis_angle(np.array([-0.3, 0.8, 0.2]), np.radians(80))
    gt = np.array([gravity_in_board(bq(1.1, np.radians(a), B_t)) for a in range(0, 46, 3)])
    gs = np.array([gravity_in_board(bq(1.1, np.radians(a), B_s)) for a in range(0, 46, 3)])
    d_t, d_s = average_gravity(gt[:1]), average_gravity(gs[:1])
    f_t, f_s = estimate_forward(gt, d_t), estimate_forward(gs, d_s)
    for pth, psh, dyaw in ((10, 40, 0), (55, 15, 0), (25, 60, 0.9)):
        g1 = gravity_in_board(bq(1.1 + dyaw, np.radians(pth), B_t))
        g2 = gravity_in_board(bq(1.1 - dyaw, np.radians(psh), B_s))
        k = sagittal_inclination(g1, d_t, f_t) - sagittal_inclination(g2, d_s, f_s)
        assert abs(k[0] - (pth - psh)) < 1e-6
    assert sagittal_inclination(np.array([0.1, 0, 0.99]), d_t, None)[0] == 0.0
    zero = np.zeros(len(gt), bool); zero[0] = True
    out = legacy_knee_angle(gt, gs, zero, np.ones(len(gt), bool))
    assert np.allclose(out, 0.0, atol=1e-9)


def test_cli_selftest_passes(capsys):
    from gaitimu.cli import main
    assert main(["selftest"]) == 0
    assert "PASS" in capsys.readouterr().out
