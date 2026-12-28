import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


JOINT_NAMES = ["joint1", "joint2", "joint3"]


class Plant3RNode(Node):
    def __init__(self):
        super().__init__("plant_3r_node")

        self.declare_parameter("rate_hz", 250.0)
        self.declare_parameter("q_init", [0.0, 0.5, 0.4])
        self.declare_parameter("payload_m3_extra", 0.0)
        self.declare_parameter("viscous_friction", [0.15, 0.15, 0.1])
        self.declare_parameter("effort_limits", [100.0, 100.0, 60.0])

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.dt = 1.0 / rate_hz
        self.q = np.asarray(self.get_parameter("q_init").value, dtype=float)
        self.q_dot = np.zeros(3, dtype=float)
        self.tau_cmd = np.zeros(3, dtype=float)

        self.L2 = 0.4
        self.L3 = 0.3
        self.g = 9.81
        self.m1 = 3.0
        self.m2 = 2.5
        self.m3 = 1.2 + float(self.get_parameter("payload_m3_extra").value)
        self.fv = np.asarray(self.get_parameter("viscous_friction").value, dtype=float)
        self.tau_lim = np.asarray(self.get_parameter("effort_limits").value, dtype=float)

        self.sub_tau = self.create_subscription(
            Float64MultiArray, "/effort_cmd", self._on_effort_cmd, 10
        )
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(self.dt, self._step)

    def _on_effort_cmd(self, msg: Float64MultiArray):
        if len(msg.data) >= 3:
            tau = np.asarray(msg.data[:3], dtype=float)
            self.tau_cmd = np.clip(tau, -self.tau_lim, self.tau_lim)

    def _dynamics_terms(self, q: np.ndarray, q_dot: np.ndarray):
        q2, q3 = q[1], q[2]
        c3 = np.cos(q3)
        s3 = np.sin(q3)

        lc2 = 0.5 * self.L2
        lc3 = 0.5 * self.L3

        I1 = 0.12
        I2 = (1.0 / 12.0) * self.m2 * self.L2**2
        I3 = (1.0 / 12.0) * self.m3 * self.L3**2

        # Matrice d'inertie reduite (plan vertical q2, q3 + base q1)
        m22 = (
            I2 + I3
            + self.m2 * lc2**2
            + self.m3 * (self.L2**2 + lc3**2 + 2.0 * self.L2 * lc3 * c3)
        )
        m23 = I3 + self.m3 * (lc3**2 + self.L2 * lc3 * c3)
        m33 = I3 + self.m3 * lc3**2

        # Couplage de base (approx. bras deploye)
        m11 = I1 + 0.5 * (m22 + m33)

        M = np.array(
            [
                [m11, 0.0, 0.0],
                [0.0, m22, m23],
                [0.0, m23, m33],
            ],
            dtype=float,
        )

        h = -self.m3 * self.L2 * lc3 * s3
        C_qdot = np.array(
            [
                0.0,
                h * q_dot[2] * (2.0 * q_dot[1] + q_dot[2]),
                -h * (q_dot[1] ** 2),
            ],
            dtype=float,
        )

        # Gravite dans le plan (q2, q3)
        G = -np.array(
           [
            0.0,
            (self.m2 * lc2 + self.m3 * self.L2) * self.g * np.cos(q2)
            + self.m3 * lc3 * self.g * np.cos(q2 + q3),
            self.m3 * lc3 * self.g * np.cos(q2 + q3),
            ],
            dtype=float,
        )

        F = self.fv * q_dot
        return M, C_qdot, G, F

    def _q_ddot(self, q: np.ndarray, q_dot: np.ndarray, tau: np.ndarray) -> np.ndarray:
        M, C_qdot, G, F = self._dynamics_terms(q, q_dot)
        return np.linalg.solve(M, tau - C_qdot - G - F)

    def _step(self):
        tau = self.tau_cmd.copy()
        h = self.dt

        # Integration RK4
        k1_q = self.q_dot
        k1_v = self._q_ddot(self.q, self.q_dot, tau)

        k2_q = self.q_dot + 0.5 * h * k1_v
        k2_v = self._q_ddot(self.q + 0.5 * h * k1_q, k2_q, tau)

        k3_q = self.q_dot + 0.5 * h * k2_v
        k3_v = self._q_ddot(self.q + 0.5 * h * k2_q, k3_q, tau)

        k4_q = self.q_dot + h * k3_v
        k4_v = self._q_ddot(self.q + h * k3_q, k4_q, tau)

        self.q = self.q + (h / 6.0) * (k1_q + 2 * k2_q + 2 * k3_q + k4_q)
        self.q_dot = self.q_dot + (h / 6.0) * (k1_v + 2 * k2_v + 2 * k3_v + k4_v)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = self.q.tolist()
        msg.velocity = self.q_dot.tolist()
        msg.effort = tau.tolist()
        self.pub_js.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Plant3RNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()