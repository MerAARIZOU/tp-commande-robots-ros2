from geometry_msgs.msg import Pose
import numpy as np
import rclpy
from rclpy.node import Node
import tf2_ros

from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from robot_3r_diff_kinematics.diff_kinematics_math import (
    compute_determinant,
    compute_jacobian,
    forward_kinematics,
)


class Robot3RInteractiveNode(Node):
    def __init__(self):
        super().__init__('robot_3r_interactive_node')

        self.declare_parameter('kp', 5.0)
        self.declare_parameter('singularity_eps', 1e-8)
        self.declare_parameter('singularity_warn_threshold', 0.01)
        self.declare_parameter('max_dq_step', 0.5)
        self.declare_parameter('ee_frame', 'ee_link')
        self.declare_parameter('q_init', [0.2, 0.5, -0.3])

        self.kp = float(self.get_parameter('kp').value)
        self.singularity_eps = float(self.get_parameter('singularity_eps').value)
        self.warn_threshold = float(self.get_parameter('singularity_warn_threshold').value)
        self.max_dq_step = float(self.get_parameter('max_dq_step').value)
        self.ee_frame = str(self.get_parameter('ee_frame').value)

        q_param = self.get_parameter('q_init').value
        self.q = np.array([float(q_param[0]), float(q_param[1]), float(q_param[2])], dtype=float)

        init_pos = np.asarray(forward_kinematics(self.q), dtype=float)
        self.target_pos = init_pos.copy()
        self._startup_ticks = 0
        self._marker_synced = False

        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.det_pub = self.create_publisher(Float64, 'jacobian_det', 10)
        self.text_marker_pub = self.create_publisher(Marker, 'jacobian_det_marker', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.server = InteractiveMarkerServer(self, 'robot_3r_interactive_server')
        self.sphere_marker = None
        self.create_interactive_marker(init_pos)

        self._publish_joint_state(self.q)

        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Nœud interactif 3R prêt.')

    def _publish_joint_state(self, q_vec):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3']
        msg.position = [float(q_vec[0]), float(q_vec[1]), float(q_vec[2])]
        self.joint_pub.publish(msg)

    def _get_ee_pose_or_fk(self):
        """Lit la position de ee_frame via TF2 si disponible, sinon forward_kinematics(q)."""
        try:
            trans = self.tf_buffer.lookup_transform(
                'base_link',
                self.ee_frame,
                rclpy.time.Time(),
            )
            t = trans.transform.translation
            return np.array([t.x, t.y, t.z], dtype=float)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return np.asarray(forward_kinematics(self.q), dtype=float)

    def _sync_marker_pose(self, pos):
        pose = Pose()
        pose.position.x = float(pos[0])
        pose.position.y = float(pos[1])
        pose.position.z = float(pos[2])
        pose.orientation.w = 1.0
        self.server.setPose('robot_3r_ee_marker', pose)
        self.server.applyChanges()

    def _set_singular_visual(self, is_singular: bool):
        if self.sphere_marker is None:
            return
        if is_singular:
            self.sphere_marker.color.r = 0.95
            self.sphere_marker.color.g = 0.10
            self.sphere_marker.color.b = 0.10
            self.sphere_marker.color.a = 0.90
        else:
            self.sphere_marker.color.r = 0.05
            self.sphere_marker.color.g = 0.45
            self.sphere_marker.color.b = 0.95
            self.sphere_marker.color.a = 0.80
        self.server.applyChanges()

    def create_interactive_marker(self, init_pos):
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = 'base_link'
        int_marker.name = 'robot_3r_ee_marker'
        int_marker.description = 'Cible EE (TP3)'

        int_marker.pose.position.x = float(init_pos[0])
        int_marker.pose.position.y = float(init_pos[1])
        int_marker.pose.position.z = float(init_pos[2])

        visual_ctrl = InteractiveMarkerControl()
        visual_ctrl.always_visible = True
        self.sphere_marker = Marker()
        self.sphere_marker.type = Marker.SPHERE
        self.sphere_marker.scale.x = 0.06
        self.sphere_marker.scale.y = 0.06
        self.sphere_marker.scale.z = 0.06
        self.sphere_marker.color.r = 0.05
        self.sphere_marker.color.g = 0.45
        self.sphere_marker.color.b = 0.95
        self.sphere_marker.color.a = 0.80
        visual_ctrl.markers.append(self.sphere_marker)
        int_marker.controls.append(visual_ctrl)

        for axis, name in [
            ((1.0, 0.0, 0.0), 'move_x'),
            ((0.0, 1.0, 0.0), 'move_y'),
            ((0.0, 0.0, 1.0), 'move_z'),
        ]:
            ctrl = InteractiveMarkerControl()
            ctrl.orientation.w = 1.0
            ctrl.orientation.x = float(axis[0])
            ctrl.orientation.y = float(axis[1])
            ctrl.orientation.z = float(axis[2])
            ctrl.name = name
            ctrl.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(ctrl)

        self.server.insert(int_marker, feedback_callback=self.process_feedback)
        self.server.applyChanges()

    def process_feedback(self, feedback):
        self.target_pos[0] = feedback.pose.position.x
        self.target_pos[1] = feedback.pose.position.y
        self.target_pos[2] = feedback.pose.position.z

    def _publish_det_marker(self, det_j, pos, is_singular: bool):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'jacobian_det_text'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(pos[0])
        marker.pose.position.y = float(pos[1])
        marker.pose.position.z = float(pos[2]) + 0.12
        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.06
        marker.color.a = 1.0

        if is_singular:
            marker.color.r = 0.95
            marker.color.g = 0.10
            marker.color.b = 0.10
            marker.text = f'SINGULARITE ! det(J) = {det_j:.5f}'
        else:
            marker.color.r = 0.10
            marker.color.g = 0.85
            marker.color.b = 0.20
            marker.text = f'det(J) = {det_j:.5f}'

        self.text_marker_pub.publish(marker)

    def control_loop(self):
        self._publish_joint_state(self.q)
        ee_pos = self._get_ee_pose_or_fk()

        if not self._marker_synced:
            self._startup_ticks += 1
            if self._startup_ticks >= 5:
                self.target_pos = ee_pos.copy()
                self._sync_marker_pose(ee_pos)
                self._marker_synced = True
            return

        current_fk = np.asarray(forward_kinematics(self.q), dtype=float)
        x_dot = self.kp * (self.target_pos - current_fk)

        J = np.asarray(compute_jacobian(self.q), dtype=float)
        det_j = compute_determinant(self.q)
        is_singular = None
        if det_j is not None:
            is_singular = abs(det_j) < self.warn_threshold

        if is_singular:
            self.get_logger().warn(
                f'Zone singulière : det(J) = {det_j:.6e}',
                throttle_duration_sec=1.0,
            )

        self._set_singular_visual(is_singular)

        if not J.size==0:

            try:
                if abs(det_j) < self.singularity_eps:
                    q_dot = np.linalg.solve(J + 1e-6 * np.eye(3), x_dot)
                else:
                    q_dot = np.linalg.solve(J, x_dot)
            except np.linalg.LinAlgError:
                q_dot = np.zeros(3, dtype=float)

            dq = np.clip(q_dot * self.dt, -self.max_dq_step, self.max_dq_step)
            self.q = self.q + dq

            det_msg = Float64()
            det_msg.data = det_j
            self.det_pub.publish(det_msg)
            self._publish_det_marker(det_j, ee_pos, is_singular)


def main(args=None):
    rclpy.init(args=args)
    node = Robot3RInteractiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()