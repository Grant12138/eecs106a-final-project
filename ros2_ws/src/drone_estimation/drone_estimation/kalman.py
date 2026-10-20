"""Constant-velocity Kalman filter for a ground target. Pure numpy."""
import numpy as np


class TargetKF:
    """State x = [px py pz vx vy vz]. Measurement z = [px py pz] in a fixed frame."""

    def __init__(self, accel_std: float = 0.5, initial_vel_std: float = 0.5):
        self.accel_std = accel_std
        self.initial_vel_std = initial_vel_std
        self.x = np.zeros(6)
        self.P = np.eye(6) * 1e3
        self.initialised = False
        self.t_last_meas = None
        self.H = np.hstack([np.eye(3), np.zeros((3, 3))])

    def reset(self):
        self.__init__(self.accel_std, self.initial_vel_std)

    def predict(self, dt: float):
        if not self.initialised or dt <= 0:
            return
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        q = self.accel_std ** 2
        G = np.vstack([np.eye(3) * 0.5 * dt * dt, np.eye(3) * dt])
        Q = G @ G.T * q
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, z: np.ndarray, R: np.ndarray, t: float):
        z = np.asarray(z, dtype=float).reshape(3)
        R = np.asarray(R, dtype=float).reshape(3, 3)
        if not self.initialised:
            self.x[:3] = z
            self.x[3:] = 0.0
            self.P = np.block([[R, np.zeros((3, 3))],
                               [np.zeros((3, 3)), np.eye(3) * self.initial_vel_std ** 2]])
            self.initialised = True
            self.t_last_meas = t
            return
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I_KH = np.eye(6) - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form
        self.t_last_meas = t

    def predict_position(self, horizon: float) -> np.ndarray:
        """Where the target will be `horizon` seconds from now (no state change)."""
        return self.x[:3] + self.x[3:] * horizon

    @property
    def position(self): return self.x[:3].copy()
    @property
    def velocity(self): return self.x[3:].copy()
    @property
    def position_std_xy(self) -> float:
        return float(np.sqrt(np.max(np.linalg.eigvalsh(self.P[:2, :2]))))
