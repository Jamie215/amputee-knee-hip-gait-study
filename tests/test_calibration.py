import numpy as np

from gaitimu.calib.anatomical_zero import zero_from_window
from gaitimu.calib.gyro_bias import estimate_bias
from gaitimu.calib.hinge_axis import estimate_hinge_axis
from gaitimu.calib.lever_arms import estimate_lever_arms, shift_to_axis
from gaitimu.model.recording import Event
from gaitimu.quat import q_from_axis_angle


def _ang(u, v):
    return np.degrees(np.arccos(min(1.0, abs(float(np.dot(u, v))))))


def test_knee_axis_within_3_deg(hip_knee_sim):
    rec, tr = hip_knee_sim
    th, sh = rec.nodes["thigh"], rec.nodes["shank"]
    ax = estimate_hinge_axis(th.gyr, sh.gyr, rec.window(5, 25))
    j1, j2 = tr.hinge_axes["knee"]
    assert _ang(ax.j1, j1) < 3 and _ang(ax.j2, j2) < 3
    assert ax.residual_rms < 0.05


def test_knee_lever_arms_within_2_cm(hip_knee_sim):
    rec, tr = hip_knee_sim
    th, sh = rec.nodes["thigh"], rec.nodes["shank"]
    lev = estimate_lever_arms(th.acc, th.gyr, sh.acc, sh.gyr, rec.fs)
    j1, j2 = tr.hinge_axes["knee"]
    est = shift_to_axis(lev.o1, lev.o2, j1, j2)
    tru = shift_to_axis(*tr.lever_arms["knee"], j1, j2)
    for e, t in zip(est, tru):
        assert np.linalg.norm(e - t) < 0.02


def test_hip_lever_arm_thigh_side(hip_knee_sim):
    rec, tr = hip_knee_sim
    p, th = rec.nodes["pelvis"], rec.nodes["thigh"]
    lev = estimate_lever_arms(p.acc, p.gyr, th.acc, th.gyr, rec.fs)
    assert np.linalg.norm(lev.o2 - tr.lever_arms["hip"][1]) < 0.03


def test_gyro_bias_rejects_moving_window():
    rng = np.random.default_rng(0)
    still = rng.normal(0.01, 0.001, (200, 3))
    r = estimate_bias(still, np.ones(200, bool))
    assert r.accepted and np.allclose(r.bias, 0.01, atol=1e-3)
    moving = still + 0.5
    assert not estimate_bias(moving, np.ones(200, bool)).accepted


def test_zero_reference_averages_still_window():
    t = np.arange(0, 3, 0.01)
    q = q_from_axis_angle(np.array([0, 1.0, 0]), np.deg2rad(10 + 0.1 * np.sin(t * 10)))
    z = zero_from_window(q, t, Event("ref", "reference", 0.5, 2.5, {"knee": 12.0}), "knee")
    assert z.gonio_deg == 12.0 and z.spread_deg < 0.5
