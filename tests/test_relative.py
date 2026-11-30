import numpy as np

from gaitimu.estimation.relative import estimate_relative
from gaitimu.quat import q_conj, q_log, q_mul, relative_quaternion


def _true_rel(tr, p, c):
    q1 = q_mul(tr.q_world_segment[p], tr.q_segment_sensor[p])
    q2 = q_mul(tr.q_world_segment[c], tr.q_segment_sensor[c])
    return relative_quaternion(q1, q2)


def test_relative_orientation_accuracy(hip_knee_sim):
    rec, tr = hip_knee_sim
    for j, (p, c) in (("knee", ("thigh", "shank")), ("hip", ("pelvis", "thigh"))):
        a, b = rec.nodes[p], rec.nodes[c]
        r = estimate_relative(a.acc, a.gyr, b.acc, b.gyr, rec.fs, *tr.lever_arms[j], link_sigma=0.3)
        err = np.degrees(np.linalg.norm(q_log(q_mul(r.q_rel, q_conj(_true_rel(tr, p, c)))), axis=1))
        walk = rec.window(28, 60)
        assert np.median(err[walk]) < 2.0, (j, np.median(err[walk]))
        assert np.percentile(err[rec.t > 5], 95) < 8.0
