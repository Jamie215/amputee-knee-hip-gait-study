import numpy as np

from gaitimu.estimation.kinematics import angular_acceleration, joint_centre_acceleration
from gaitimu.quat import q_mul, q_rotate


def test_still_accel_is_gravity(hip_knee_sim):
    rec, _ = hip_knee_sim
    m = rec.window(0.5, 4.0)
    for nd in rec.nodes.values():
        assert abs(np.linalg.norm(nd.acc[m], axis=1).mean() - 9.80665) < 0.1
        assert np.abs(nd.gyr[m]).max() < 0.05


def test_signals_are_realistic(hip_knee_sim):
    rec, _ = hip_knee_sim
    for nd in rec.nodes.values():
        assert np.linalg.norm(nd.acc, axis=1).max() < 40       # no numerical spikes
        assert np.abs(nd.gyr).max() < 12


def test_truth_lever_arms_make_joint_accelerations_agree(hip_knee_sim):
    """Both sensors shifted to the true joint centre see the same acceleration (in the world)."""
    rec, tr = hip_knee_sim
    for j, (p, c) in (("knee", ("thigh", "shank")), ("hip", ("pelvis", "thigh"))):
        o1, o2 = tr.lever_arms[j]
        a, b = rec.nodes[p], rec.nodes[c]
        a1 = joint_centre_acceleration(a.acc, a.gyr, angular_acceleration(a.gyr, rec.fs), o1)
        a2 = joint_centre_acceleration(b.acc, b.gyr, angular_acceleration(b.gyr, rec.fs), o2)
        q1 = q_mul(tr.q_world_segment[p], tr.q_segment_sensor[p])
        q2 = q_mul(tr.q_world_segment[c], tr.q_segment_sensor[c])
        diff = np.linalg.norm(q_rotate(q1, a1) - q_rotate(q2, a2), axis=1)
        assert np.median(diff) < 0.3, (j, np.median(diff))
