#!/usr/bin/env python3
"""
Nœud ROS 2 : inverse_kinematics_node
Package : robot_3r_ik

Modèle géométrique direct inversé :
    x = cos(q1) * [L2 * cos(q2) + L3 * cos(q2 + q3)]
    y = sin(q1) * [L2 * cos(q2) + L3 * cos(q2 + q3)]
    z = -L2 * sin(q2) - L3 * sin(q2 + q3) + L1 + L0
"""

import math
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class AnalyticalIKNode(Node):
    def __init__(self) -> None:
        super().__init__("robot_3r_ik_node")

        # --- Paramètres géométriques (m) ---
        self.declare_parameter("L0", 0.1)
        self.declare_parameter("L1", 0.3)
        self.declare_parameter("L2", 0.4)
        self.declare_parameter("L3", 0.3)

        # --- Limites articulaires (rad) ---
        self.declare_parameter("q1_limits", [-math.pi, math.pi])
        self.declare_parameter("q2_limits", [-math.pi / 2.0, math.pi / 2.0])
        self.declare_parameter("q3_limits", [-math.pi, math.pi])

        # --- Options ---
        self.declare_parameter("enforce_joint_limits", True)
        self.declare_parameter("eps_axis", 1e-6)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.L0 = float(self.get_parameter("L0").value)
        self.L1 = float(self.get_parameter("L1").value)
        self.L2 = float(self.get_parameter("L2").value)
        self.L3 = float(self.get_parameter("L3").value)

        self.q1_min, self.q1_max = [float(v) for v in self.get_parameter("q1_limits").value]
        self.q2_min, self.q2_max = [float(v) for v in self.get_parameter("q2_limits").value]
        self.q3_min, self.q3_max = [float(v) for v in self.get_parameter("q3_limits").value]

        self.enforce_limits = bool(self.get_parameter("enforce_joint_limits").value)
        self.eps_axis = float(self.get_parameter("eps_axis").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self.H = self.L0 + self.L1
        self.joint_names = ["joint1", "joint2", "joint3"]
        self.current_q: Optional[Tuple[float, float, float]] = None

        # --- Subscribers & Publishers ---
        self.target_sub = self.create_subscription(
            Point,
            "/target_ee_position",
            self.target_callback,
            10,
        )
        self.joint_state_pub = self.create_publisher(
            JointState,
            "/joint_states",
            10,
        )
        self.all_solutions_pub = self.create_publisher(
            Float64MultiArray,
            "/ik_solutions",
            10,
        )

        self.timer = self.create_timer(1.0 / max(rate_hz, 1.0), self.timer_callback)

        self.get_logger().info(
            f"analytical_ik_node démarré (L0={self.L0}, L1={self.L1}, L2={self.L2}, L3={self.L3})."
        )

    @staticmethod
    def _wrap_to_pi(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _within_limits(self, q1: float, q2: float, q3: float) -> bool:
        if not self.enforce_limits:
            return True

        tol = 1e-6
        q1_w = self._wrap_to_pi(q1)
        q2_w = self._wrap_to_pi(q2)
        q3_w = self._wrap_to_pi(q3)

        return (
            (self.q1_min - tol) <= q1_w <= (self.q1_max + tol)
            and (self.q2_min - tol) <= q2_w <= (self.q2_max + tol)
            and (self.q3_min - tol) <= q3_w <= (self.q3_max + tol)
        )

    def compute_ik(self, x: float, y: float, z: float) -> List[Tuple[float, float, float]]:
        solutions: List[Tuple[float, float, float]] = []

        # === VOTRE CODE ICI ===
        # 1. Calculer q1 et r (penser au cas particulier x ≈ 0, y ≈ 0)
        # 2. Calculer z_prime = z - self.H
        # 3. Calculer cos(q3), vérifier l'atteignabilité, puis déduire q3
        # 4. Calculer q2 à l'aide de atan2
        # 5. Normaliser (self._wrap_to_pi), vérifier les limites (self._within_limits)
        #    et ajouter les solutions valides avec solutions.append((q1_n, q2_n, q3_n))

        return solutions

    def target_callback(self, msg: Point) -> None:
        x, y, z = float(msg.x), float(msg.y), float(msg.z)
        solutions = self.compute_ik(x, y, z)

        if not solutions:
            self.get_logger().warn(
                f"Aucune solution valide pour ({x:.3f}, {y:.3f}, {z:.3f})."
            )
            return

        self.current_q = solutions[0]
        self._publish_joint_state(self.current_q)

        arr_msg = Float64MultiArray()
        arr_msg.data = [angle for sol in solutions for angle in sol]
        self.all_solutions_pub.publish(arr_msg)

        sol_str = ", ".join([f"({s[0]:.3f}, {s[1]:.3f}, {s[2]:.3f})" for s in solutions])
        self.get_logger().info(
            f"Cible ({x:.3f}, {y:.3f}, {z:.3f}) -> {len(solutions)} solution(s) : {sol_str}"
        )

    def _publish_joint_state(self, q: Tuple[float, float, float]) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = [float(q[0]), float(q[1]), float(q[2])]
        self.joint_state_pub.publish(js)

    def timer_callback(self) -> None:
        if self.current_q is not None:
            self._publish_joint_state(self.current_q)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AnalyticalIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()