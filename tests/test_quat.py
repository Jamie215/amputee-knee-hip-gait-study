import math

import numpy as np

from gaitimu.quat import (average_quaternion, gravity_in_board, q_conj, q_exp, q_from_axis_angle,
                          q_from_rotmat, q_log, q_mul, q_rotate, q_to_rotmat, relative_quaternion,
                          skew, twist_angle)

rng = np.random.default_rng(0)


def angle_deg(q):
    return math.degrees(2 * math.acos(min(1.0, abs(q[0]))))


def test_composition_and_inverse():
    q45 = q_from_axis_angle([0, 0, 1], math.radians(45))
    assert abs(angle_deg(q45) - 45) < 1e-9
    assert abs(angle_deg(q_mul(q45, q45)) - 90) < 1e-9
    assert angle_deg(q_mul(q45, q_conj(q45))) < 1e-9


def test_rotate_matches_matrix_and_roundtrip():
    q = q_exp(rng.normal(size=(20, 3)))
    v = rng.normal(size=(20, 3))
    R = q_to_rotmat(q)
    assert np.allclose(q_rotate(q, v), np.einsum("nij,nj->ni", R, v))
    assert np.allclose(np.abs(np.sum(q_from_rotmat(R) * q, axis=1)), 1.0)


def test_exp_log_roundtrip():
    v = rng.normal(size=(50, 3)) * 0.8
    assert np.allclose(q_log(q_exp(v)), v, atol=1e-9)


def test_skew_is_cross_product():
    a, b = rng.normal(size=3), rng.normal(size=3)
    assert np.allclose(skew(a) @ b, np.cross(a, b))


def test_twist_angle_isolates_axis():
    axis = np.array([0.0, 1.0, 0.0])
    q = q_mul(q_from_axis_angle(axis, 0.7), q_from_axis_angle([1, 0, 0], 0.0))
    assert abs(twist_angle(q, axis) - 0.7) < 1e-9
    assert abs(twist_angle(q, -axis) + 0.7) < 1e-9


def test_average_quaternion_sign_safe():
    base = q_from_axis_angle([0.1, 0.2, 0.97], math.radians(15))
    jit = np.array([q_mul(base, q_from_axis_angle([1, 0, 0], math.radians(d))) for d in (-0.5, 0, 0.5)])
    jit[1] = -jit[1]  # same rotation, opposite sign
    avg = average_quaternion(jit)
    assert angle_deg(q_mul(q_conj(avg), base)) < 1.0


def test_relative_quaternion_frame_independent():
    q1, q2 = q_exp(rng.normal(size=3)), q_exp(rng.normal(size=3))
    world = q_exp(rng.normal(size=3))
    r1 = relative_quaternion(q1, q2)
    r2 = relative_quaternion(q_mul(world, q1), q_mul(world, q2))
    assert abs(abs(np.dot(r1, r2)) - 1) < 1e-9


def test_gravity_in_board_unit_and_yaw_invariant():
    q = q_from_axis_angle([1, 0, 0], 0.4)
    g = gravity_in_board(q)
    assert abs(np.linalg.norm(g) - 1) < 1e-12
    qy = q_mul(q_from_axis_angle([0, 0, 1], 1.3), q)
    assert np.allclose(gravity_in_board(qy), g)
