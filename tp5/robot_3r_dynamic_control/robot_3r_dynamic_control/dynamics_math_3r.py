# dynamics_math_3r.py
import numpy as np

JOINT_NAMES_3R = ["joint1", "joint2", "joint3"]
EFFORT_LIMITS_3R = np.array([100.0, 100.0, 60.0], dtype=float)


class DynamicsModel3R:
    def __init__(self, m3_extra: float = 0.0, gravity: float = 9.81):
        self.L2 = 0.4
        self.L3 = 0.3
        self.g = float(gravity)
        self.m1 = 3.0
        self.m2 = 2.5
        self.m3 = 1.2 + float(m3_extra)

    def mass_matrix(self, q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        c3 = np.cos(q[2])
        lc2, lc3 = 0.5 * self.L2, 0.5 * self.L3
        I1 = 0.12
        I2 = (1.0 / 12.0) * self.m2 * self.L2**2
        I3 = (1.0 / 12.0) * self.m3 * self.L3**2
        m22 = I2 + I3 + self.m2 * lc2**2 + self.m3 * (self.L2**2 + lc3**2 + 2.0 * self.L2 * lc3 * c3)
        m23 = I3 + self.m3 * (lc3**2 + self.L2 * lc3 * c3)
        m33 = I3 + self.m3 * lc3**2
        m11 = I1 + 0.5 * (m22 + m33)
        return np.array([[m11, 0.0, 0.0], [0.0, m22, m23], [0.0, m23, m33]], dtype=float)

    def coriolis_term(self, q: np.ndarray, q_dot: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        q_dot = np.asarray(q_dot, dtype=float)
        h = -self.m3 * self.L2 * (0.5 * self.L3) * np.sin(q[2])
        return np.array(
            [0.0, h * q_dot[2] * (2.0 * q_dot[1] + q_dot[2]), -h * (q_dot[1] ** 2)],
            dtype=float,
        )

    def gravity_vector(self, q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        q2, q3 = q[1], q[2]
        lc2, lc3 = 0.5 * self.L2, 0.5 * self.L3
        return -np.array(
            [
                0.0,
                (self.m2 * lc2 + self.m3 * self.L2) * self.g * np.cos(q2)
                + self.m3 * lc3 * self.g * np.cos(q2 + q3),
                self.m3 * lc3 * self.g * np.cos(q2 + q3),
            ],
            dtype=float,
        )

    def inverse_dynamics(self, q: np.ndarray, q_dot: np.ndarray, q_ddot: np.ndarray) -> np.ndarray:
        M = self.mass_matrix(q)
        C_qdot = self.coriolis_term(q, q_dot)
        G = self.gravity_vector(q)
        return M @ np.asarray(q_ddot, dtype=float) + C_qdot + G

    @staticmethod
    def clip_efforts(tau: np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(tau, dtype=float), -EFFORT_LIMITS_3R, EFFORT_LIMITS_3R)