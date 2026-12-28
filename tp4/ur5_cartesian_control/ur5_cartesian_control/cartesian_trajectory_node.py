import math
import os
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import tf2_ros
from visualization_msgs.msg import Marker

from ur5_cartesian_control.cartesian_math import (
    compute_numerical_jacobian,
    compute_safe_joint_velocities,
    velocity_transport_matrix,
)


def transform_msg_to_matrix(transform_stamped):
    """Convertit un message geometry_msgs/TransformStamped en matrice homogene 4x4."""
    t = transform_stamped.transform.translation
    q = transform_stamped.transform.rotation

    # Normalisation du quaternion [x, y, z, w]
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if norm == 0.0:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    else:
        qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm

    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz

    R = np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )

    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class CartesianTrajectoryNode(Node):
    def __init__(self):
        super().__init__("cartesian_trajectory_node")

        # Parametres de simulation et de commande
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_frame", "tool0")
        self.declare_parameter("joint_names", [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ])
        self.declare_parameter("joint_frames", [
            "shoulder_link",
            "upper_arm_link",
            "forearm_link",
            "wrist_1_link",
            "wrist_2_link",
            "wrist_3_link",
        ])
        # Axes locaux de rotation a verifier selon l'URDF de l'UR5
        self.declare_parameter("joint_axes", ["z", "z", "z", "z", "z", "z"])
        self.declare_parameter("position_only", True)
        self.declare_parameter("kp", 2.0)
        self.declare_parameter("rcond", 1e-3)
        self.declare_parameter("max_joint_vel", 1.5)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("trajectory_type", "line")  # "line" ou "circle"
        self.declare_parameter("trajectory_duration", 6.0)

        # Configuration initiale et persistance de la position courante entre lancements
        self.declare_parameter("initial_q", [0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        self.declare_parameter("state_file", "/tmp/ur5_current_q.npy")
        self.declare_parameter("reset_to_initial", False)

        self.base_frame = self.get_parameter("base_frame").value
        self.ee_frame = self.get_parameter("ee_frame").value
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.joint_frames = list(self.get_parameter("joint_frames").value)
        self.joint_axes = list(self.get_parameter("joint_axes").value)
        self.position_only = bool(self.get_parameter("position_only").value)
        self.kp = float(self.get_parameter("kp").value)
        self.rcond = float(self.get_parameter("rcond").value)
        self.max_joint_vel = float(self.get_parameter("max_joint_vel").value)
        self.rate_hz = float(self.get_parameter("control_rate").value)
        self.trajectory_type = str(self.get_parameter("trajectory_type").value)
        self.trajectory_duration = float(self.get_parameter("trajectory_duration").value)
        self.state_file = str(self.get_parameter("state_file").value)
        self.reset_to_initial = bool(self.get_parameter("reset_to_initial").value)

        initial_q = np.array(self.get_parameter("initial_q").value, dtype=float)
        self.q = self._load_initial_state(initial_q)
        self.q_dot = np.zeros_like(self.q)
        self.dt = 1.0 / self.rate_hz
        self.elapsed_time = 0.0
        self.start_pos = None
        self.finish_logged = False

        # TF2 pour lire les transformations entre reperes
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # QoS Transient Local : RViz2 recoit et conserve le marker meme apres la fin
        marker_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers : etat articulaire (avec vitesses) et trace dans RViz2
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.marker_pub = self.create_publisher(
            Marker, "/cartesian_trajectory_marker", marker_qos
        )

        self.trajectory_marker = Marker()
        self.trajectory_marker.header.frame_id = self.base_frame
        self.trajectory_marker.ns = "ur5_trajectory"
        self.trajectory_marker.id = 0
        self.trajectory_marker.type = Marker.LINE_STRIP
        self.trajectory_marker.action = Marker.ADD
        self.trajectory_marker.scale.x = 0.01  # epaisseur du trait (m)
        self.trajectory_marker.color.r = 0.1
        self.trajectory_marker.color.g = 0.8
        self.trajectory_marker.color.b = 0.2
        self.trajectory_marker.color.a = 0.9

        # Publication initiale de l'etat articulaire
        self.publish_joint_state()

        self.timer = self.create_timer(self.dt, self.control_step)
        self.get_logger().info("Noeud cartesian_trajectory_node demarre.")

    def _load_initial_state(self, fallback_q):
        """Charge la derniere configuration q sauvegardee si disponible."""
        if not self.reset_to_initial and self.state_file and os.path.exists(self.state_file):
            try:
                loaded_q = np.load(self.state_file)
                if loaded_q.shape == fallback_q.shape:
                    self.get_logger().info(
                        f"Reprise depuis la position courante sauvegardee ({self.state_file})."
                    )
                    return loaded_q.astype(float)
            except Exception as exc:
                self.get_logger().warn(
                    f"Impossible de charger {self.state_file} ({exc}), utilisation de initial_q."
                )

        self.get_logger().info("Demarrage sur la configuration initiale initial_q.")
        return fallback_q.copy()

    def _save_current_state(self):
        """Sauvegarde la configuration articulaire courante sur disque."""
        if not self.state_file:
            return
        try:
            np.save(self.state_file, self.q)
        except Exception as exc:
            self.get_logger().warn(
                f"Impossible de sauvegarder {self.state_file} ({exc}).",
                throttle_duration_sec=5.0,
            )

    def lookup_matrix(self, target_frame, source_frame):
        """Retourne la matrice homogene 4x4 T_{target<-source}."""
        tf_msg = self.tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            rclpy.time.Time(),
        )
        return transform_msg_to_matrix(tf_msg)

    def compute_desired_position(self, p_init, t):
        """Genere une position cible p_des(t) dans le repere de base."""
        if self.trajectory_duration <= 0.0:
            return p_init.copy()

        s = min(max(t / self.trajectory_duration, 0.0), 1.0)
        # Profil lisse (rampe cubique) pour eviter les sauts au demarrage et a l'arrivee
        sigma = 3.0 * s * s - 2.0 * s * s * s

        if self.trajectory_type == "circle":
            radius = 0.08
            angle = 2.0 * math.pi * sigma
            return p_init + np.array(
                [
                    radius * (math.cos(angle) - 1.0),
                    radius * math.sin(angle),
                    0.0,
                ],
                dtype=float,
            )

        # Par defaut : segment rectiligne de 15 cm le long de X
        delta_p = np.array([0.15, 0.0, 0.0], dtype=float)
        return p_init + sigma * delta_p

    def publish_joint_state(self):
        """Publie les positions et vitesses articulaires courantes sur /joint_states."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.q.tolist()
        msg.velocity = self.q_dot.tolist()
        self.joint_pub.publish(msg)

    def publish_marker_point(self, pos_3d):
        """Ajoute la position courante de l'effecteur au trace de trajectoire RViz2."""
        pt = Point()
        pt.x = float(pos_3d[0])
        pt.y = float(pos_3d[1])
        pt.z = float(pos_3d[2])
        self.trajectory_marker.header.stamp = self.get_clock().now().to_msg()
        self.trajectory_marker.points.append(pt)
        if len(self.trajectory_marker.points) > 500:
            self.trajectory_marker.points.pop(0)
        self.marker_pub.publish(self.trajectory_marker)

    def control_step(self):
        """Execute un pas de la boucle de controle cartesien en vitesse."""
        # Mise a jour des parametres a chaque lancement / en cours d'execution
        self.kp = float(self.get_parameter("kp").value)
        self.rcond = float(self.get_parameter("rcond").value)
        self.max_joint_vel = float(self.get_parameter("max_joint_vel").value)
        self.trajectory_type = str(self.get_parameter("trajectory_type").value)
        self.trajectory_duration = float(self.get_parameter("trajectory_duration").value)

        try:
            T_base_ee = self.lookup_matrix(self.base_frame, self.ee_frame)
            transforms_j_to_ee = [
                self.lookup_matrix(frame, self.ee_frame) for frame in self.joint_frames
            ]
        except Exception as exc:
            self.get_logger().warn(
                f"TF2 indisponible ({exc}), publication de l'etat courant.",
                throttle_duration_sec=2.0,
            )
            self.publish_joint_state()
            return

        current_pos = T_base_ee[:3, 3]
        if self.start_pos is None:
            self.start_pos = current_pos.copy()

        # Une fois la trajectoire terminee : on arrete d'afficher les vitesses et on fige q_dot = 0
        if self.elapsed_time >= self.trajectory_duration:
            if not self.finish_logged:
                self._save_current_state()
                self.get_logger().info(
                    "Trajectoire terminee : affichage des vitesses arrete, trace conservee."
                )
                self.finish_logged = True

            self.q_dot = np.zeros_like(self.q)
            self.publish_joint_state()
            self.publish_marker_point(current_pos)
            return

        self.elapsed_time += self.dt
        desired_pos = self.compute_desired_position(self.start_pos, self.elapsed_time)

        # 1. Erreur et consigne de vitesse lineaire dans le repere de base
        pos_error_base = desired_pos - current_pos
        v_lin_base = self.kp * pos_error_base

        # 2. Transport de la vitesse spatiale vers le repere effecteur (ee)
        T_v_base_to_ee = velocity_transport_matrix(T_base_ee)
        v_spatial_base = np.concatenate([v_lin_base, np.zeros(3)])
        v_spatial_ee = T_v_base_to_ee @ v_spatial_base

        if self.position_only:
            v_ee_target = v_spatial_ee[:3]
        else:
            v_ee_target = v_spatial_ee

        # 3. Jacobienne numerique et resolution par pseudo-inverse securisee
        J = compute_numerical_jacobian(
            transforms_j_to_ee,
            axes=self.joint_axes,
            position_only=self.position_only,
        )
        self.q_dot, singular_values = compute_safe_joint_velocities(
            J,
            v_ee_target,
            rcond=self.rcond,
            max_joint_vel=self.max_joint_vel,
        )

        # 4. Integration, sauvegarde et publication de l'etat articulaire + trace RViz2
        self.q = self.q + self.q_dot * self.dt
        self._save_current_state()
        self.publish_joint_state()
        self.publish_marker_point(current_pos)

        max_vel_obs = float(np.max(np.abs(self.q_dot)))
        min_sv = float(np.min(singular_values)) if singular_values.size > 0 else 0.0
        self.get_logger().info(
            f"err={np.linalg.norm(pos_error_base):.4f} m | "
            f"max|q_dot|={max_vel_obs:.3f} rad/s | min_sv={min_sv:.4f}",
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = CartesianTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._save_current_state()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()