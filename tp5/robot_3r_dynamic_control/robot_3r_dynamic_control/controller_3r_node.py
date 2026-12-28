import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robot_3r_dynamic_control.dynamics_math_3r import DynamicsModel3R


class Controller3RNode(Node):
    def __init__(self):
        super().__init__("controller_3r_node")

        self.declare_parameter("control_mode", "gravity_only")
        self.declare_parameter("kp", 0.0)
        self.declare_parameter("kd", 0.0)
        self.declare_parameter("traj_omega", 0.5)
        self.declare_parameter("model_payload_m3_extra", 0.0)
        self.declare_parameter("q_target", [0.0, 0.3, 0.2])
        self.declare_parameter("traj_amp", [0.0, 0.25, 0.25])
        self.declare_parameter("rate_hz", 250.0)

        self.control_mode = str(self.get_parameter("control_mode").value)
        kp_val = float(self.get_parameter("kp").value)
        kd_val = float(self.get_parameter("kd").value)
        self.omega = float(self.get_parameter("traj_omega").value)
        payload_extra = float(self.get_parameter("model_payload_m3_extra").value)
        self.q_target = np.asarray(self.get_parameter("q_target").value, dtype=float)
        self.traj_amp = np.asarray(self.get_parameter("traj_amp").value, dtype=float)
        rate_hz = float(self.get_parameter("rate_hz").value)

        self.Kp = np.diag([kp_val, kp_val, kp_val])
        self.Kd = np.diag([kd_val, kd_val, kd_val])

        self.model = DynamicsModel3R(payload_m3_extra=payload_extra)

        self.joint_names = ["joint1", "joint2", "joint3"]
        self.q = np.zeros(3, dtype=float)
        self.q_dot = np.zeros(3, dtype=float)
        self.has_state = False
        self.t0 = self.get_clock().now().nanoseconds * 1e-9

        self.sub_state = self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10
        )
        self.pub_effort = self.create_publisher(Float64MultiArray, "/effort_cmd", 10)
        self.pub_error = self.create_publisher(Float64MultiArray, "/tracking_error", 10)

        self.timer = self.create_timer(1.0 / rate_hz, self._loop)
        self.get_logger().info(
            f"Contrôleur 3R prêt | mode={self.control_mode}, kp={kp_val}, kd={kd_val}, omega={self.omega}"
        )

    def _on_joint_states(self, msg: JointState):
        if len(msg.position) < 3:
            return
        name_to_idx = {n: i for i, n in enumerate(msg.name)}
        try:
            idxs = [name_to_idx[n] for n in self.joint_names]
        except KeyError:
            idxs = [0, 1, 2]

        self.q = np.array([msg.position[i] for i in idxs], dtype=float)
        if len(msg.velocity) >= 3:
            self.q_dot = np.array([msg.velocity[i] for i in idxs], dtype=float)
        self.has_state = True

    def _traj(self, t: float):
        # VOTRE CODE ICI
        raise NotImplementedError("Implémenter _traj(t)")

    def _compute_control(self, t: float) :
        q = self.q.copy()
        q_dot = self.q_dot.copy()

        if self.control_mode == "computed_torque":
            q_d, q_dot_d, q_ddot_d = self._traj(t)
        else:
            q_d = self.q_target.copy()
            q_dot_d = np.zeros(3, dtype=float)
            q_ddot_d = np.zeros(3, dtype=float)

        e = q_d - q
        e_dot = q_dot_d - q_dot

        if self.control_mode == "gravity_only":
            tau = self.model.gravity_vector(q)
        elif self.control_mode == "pd_only":
            tau = self.Kp @ e + self.Kd @ e_dot
        elif self.control_mode == "pd_gravity":
            # VOTRE CODE ICI
            raise NotImplementedError("Implémenter pd_gravity")
        elif self.control_mode == "computed_torque":
            # VOTRE CODE ICI
            raise NotImplementedError("Implémenter computed_torque")
        else:
            self.get_logger().warn(f"Mode inconnu '{self.control_mode}', couple nul.")
            tau = np.zeros(3, dtype=float)

        tau = self.model.clip_efforts(tau)
        return tau, e

    def _loop(self):
        if not self.has_state:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        t = now - self.t0

        tau, e = self._compute_control(t)

        msg_tau = Float64MultiArray()
        msg_tau.data = [float(x) for x in tau]
        self.pub_effort.publish(msg_tau)

        msg_err = Float64MultiArray()
        msg_err.data = [float(x) for x in e]
        self.pub_error.publish(msg_err)


def main(args=None):
    rclpy.init(args=args)
    node = Controller3RNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()