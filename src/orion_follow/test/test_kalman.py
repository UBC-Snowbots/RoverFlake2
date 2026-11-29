"""kalman.py: constant-velocity filter behaviour (no ROS)."""

import math
import pathlib
import sys

import numpy as np
import pytest

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from orion_follow.kalman import CHI2_2DOF_99, ConstantVelocityKalman, polar_covariance  # noqa: E402

R_SMALL = np.diag([0.05 ** 2, 0.05 ** 2])


def run_constant_velocity(seconds=6.0, rate=15.0, noise=0.05, seed=1):
    rng = np.random.default_rng(seed)
    kf = ConstantVelocityKalman(accel_sigma=0.5)
    start, vel = np.array([6.0, 0.0]), np.array([-0.5, 0.2])
    n = int(seconds * rate)
    for i in range(n):
        t = i / rate
        truth = start + vel * t
        z = truth + rng.normal(0.0, noise, 2)
        if not kf.initialized:
            kf.init(t, z, R_SMALL)
        else:
            kf.predict(t)
            kf.update(z, R_SMALL)
    return kf, start + vel * ((n - 1) / rate), vel


def test_converges_to_position_and_velocity_of_a_constant_velocity_target():
    kf, truth, vel = run_constant_velocity()
    assert np.linalg.norm(kf.position - truth) < 0.08
    assert np.linalg.norm(kf.velocity - vel) < 0.1


def test_filtered_position_is_less_noisy_than_the_measurements():
    rng = np.random.default_rng(3)
    kf = ConstantVelocityKalman(accel_sigma=0.3)
    raw_err, filt_err = [], []
    for i in range(200):
        truth = np.array([5.0 - 0.01 * i, 1.0])
        z = truth + rng.normal(0.0, 0.1, 2)
        R = np.diag([0.01, 0.01])
        if not kf.initialized:
            kf.init(float(i), z, R)
        else:
            kf.predict(float(i) * 0.1)
            kf.update(z, R)
        if i > 50:
            raw_err.append(np.linalg.norm(z - truth))
            filt_err.append(np.linalg.norm(kf.position - truth))
    assert np.mean(filt_err) < np.mean(raw_err)


def test_coasting_extrapolates_with_the_learned_velocity_and_grows_uncertain():
    kf, truth, vel = run_constant_velocity()
    t0 = kf.t
    before = kf.position_covariance.trace()
    kf.predict(t0 + 0.5)
    assert np.linalg.norm(kf.position - (truth + vel * 0.5)) < 0.1
    assert kf.position_covariance.trace() > before
    kf.predict(t0 + 2.0)
    assert kf.position_covariance.trace() > 4 * before


def test_update_shrinks_the_covariance():
    kf = ConstantVelocityKalman()
    kf.init(0.0, [4.0, 0.0], np.diag([0.5, 0.5]))
    before = kf.position_covariance.trace()
    kf.predict(0.1)
    kf.update([4.0, 0.0], np.diag([0.01, 0.01]))
    assert kf.position_covariance.trace() < before


def test_late_measurements_do_not_move_the_filter_backwards():
    kf = ConstantVelocityKalman()
    kf.init(1.0, [4.0, 0.0], R_SMALL)
    kf.predict(0.5)
    assert kf.t == 1.0


def test_gate_accepts_a_consistent_measurement_and_rejects_a_jump():
    kf = ConstantVelocityKalman()
    kf.init(0.0, [4.0, 0.0], R_SMALL)
    kf.predict(0.07)
    assert kf.mahalanobis2([4.02, 0.01], R_SMALL) < CHI2_2DOF_99
    assert kf.mahalanobis2([5.5, 1.0], R_SMALL) > CHI2_2DOF_99


def test_covariance_stays_symmetric_positive_definite():
    kf, *_ = run_constant_velocity()
    assert np.allclose(kf.P, kf.P.T, atol=1e-12)
    assert np.all(np.linalg.eigvalsh(kf.P) > 0.0)


def test_polar_covariance_puts_range_noise_along_the_line_of_sight():
    straight = polar_covariance(4.0, 0.0, 0.2, 0.01)
    assert straight[0, 0] == pytest.approx(0.2 ** 2)  # range noise is along x
    assert straight[1, 1] == pytest.approx((4.0 * 0.01) ** 2)  # bearing noise across
    side = polar_covariance(4.0, math.pi / 2, 0.2, 0.01)
    assert side[1, 1] == pytest.approx(0.2 ** 2, abs=1e-12)
    assert side[0, 0] == pytest.approx((4.0 * 0.01) ** 2, abs=1e-12)
    assert np.allclose(straight, straight.T)


def test_radial_sigma_matches_the_covariance_along_the_line_of_sight():
    kf = ConstantVelocityKalman()
    kf.init(0.0, [4.0, 0.0], np.diag([0.04, 0.0004]))
    assert kf.radial_sigma() == pytest.approx(0.2)
