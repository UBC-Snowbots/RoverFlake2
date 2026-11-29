"""Constant-velocity Kalman filter on (x, y) in camera_link (pure numpy, no ROS).

The mini rover has no odometry, so the filter runs in the rover-fixed camera_link frame.
That means the state is the astronaut's position relative to the rover: when the rover
drives, the astronaut's apparent velocity includes the rover's own motion, which is why the
default process noise is generous.
"""

import math

import numpy as np

# 99 % chi-square for 2 degrees of freedom.
CHI2_2DOF_99 = 9.210


def polar_covariance(range_m, bearing, sigma_range, sigma_bearing):
    """2x2 covariance in (x, y) of a range and bearing measurement.

    Range noise acts along the line of sight, bearing noise across it (range * sigma_bearing).
    """
    c, s = math.cos(bearing), math.sin(bearing)
    rot = np.array([[c, -s], [s, c]])
    diag = np.diag([sigma_range ** 2, (range_m * sigma_bearing) ** 2])
    return rot @ diag @ rot.T


class ConstantVelocityKalman:
    """State [x, y, vx, vy]; white-noise acceleration process model."""

    def __init__(self, accel_sigma=1.5, init_velocity_sigma=1.0):
        self.accel_sigma = float(accel_sigma)
        self.init_velocity_sigma = float(init_velocity_sigma)
        self.x = np.zeros(4)
        self.P = np.eye(4)
        self.t = None

    @property
    def initialized(self):
        return self.t is not None

    @property
    def position(self):
        return self.x[:2].copy()

    @property
    def velocity(self):
        return self.x[2:].copy()

    @property
    def position_covariance(self):
        return self.P[:2, :2].copy()

    def init(self, t, xy, R):
        self.x = np.array([xy[0], xy[1], 0.0, 0.0])
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = R
        self.P[2, 2] = self.P[3, 3] = self.init_velocity_sigma ** 2
        self.t = float(t)

    def predict(self, t):
        """Advance to time t. Times before the filter time (late measurements) are ignored."""
        dt = t - self.t
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.accel_sigma ** 2
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = np.zeros((4, 4))
        for i in (0, 1):
            Q[i, i] = q * dt4 / 4.0
            Q[i, i + 2] = Q[i + 2, i] = q * dt3 / 2.0
            Q[i + 2, i + 2] = q * dt2
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = float(t)

    def innovation(self, xy, R):
        """(innovation vector, innovation covariance) for a position measurement."""
        S = self.P[:2, :2] + R
        return np.asarray(xy, dtype=float) - self.x[:2], S

    def mahalanobis2(self, xy, R):
        y, S = self.innovation(xy, R)
        return float(y @ np.linalg.solve(S, y))

    def update(self, xy, R):
        """Standard Kalman position update; returns the squared Mahalanobis distance."""
        y, S = self.innovation(xy, R)
        K = self.P[:, :2] @ np.linalg.inv(S)
        d2 = float(y @ np.linalg.solve(S, y))
        self.x = self.x + K @ y
        I_KH = np.eye(4)
        I_KH[:, :2] -= K
        # Joseph form keeps P symmetric positive definite.
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return d2

    def radial_sigma(self):
        """One-sigma uncertainty of the range from the rover, from the position covariance."""
        r = float(np.hypot(self.x[0], self.x[1]))
        if r < 1e-6:
            return math.sqrt(float(np.trace(self.P[:2, :2])) / 2.0)
        u = self.x[:2] / r
        return math.sqrt(float(u @ self.P[:2, :2] @ u))
