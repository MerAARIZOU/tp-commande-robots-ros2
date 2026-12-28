import math
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def quaternion_from_euler(ai, aj, ak):
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci = math.cos(ai)
    si = math.sin(ai)
    cj = math.cos(aj)
    sj = math.sin(aj)
    ck = math.cos(ak)
    sk = math.sin(ak)
    cc = ci * ck
    cs = ci * sk
    sc = si * ck
    ss = si * sk

    q = np.empty((4,))
    q[0] = cj * sc - sj * cs
    q[1] = cj * ss + sj * cc
    q[2] = cj * cs - sj * sc
    q[3] = cj * cc + sj * ss

    return q


class FixedFrameBroadcaster(Node):

    def __init__(self):
        super().__init__("tf2_broadcaster")

        # Initialisation du broadcast de transformations
        self.tf_broadcaster = TransformBroadcaster(self)

        # Création d'un timer de 100 ms (0.1 s)
        self.timer = self.create_timer(0.1, self.broadcast_timer_callback)

    def broadcast_timer_callback(self):
        now = self.get_clock().now().to_msg()

        # -------------------------------------------------------------
        # 1. Transformation entre frame1 (parent) et frame2 (enfant)
        # -------------------------------------------------------------
        t1 = TransformStamped()
        t1.header.stamp = now
        t1.header.frame_id = "frame1"
        t1.child_frame_id = "frame2"

        t1.transform.translation.x = 0.0
        t1.transform.translation.y = 1.0
        t1.transform.translation.z = 0.0

        q1 = quaternion_from_euler(3.14, 0.0, 1.57)
        t1.transform.rotation.x = q1[0]
        t1.transform.rotation.y = q1[1]
        t1.transform.rotation.z = q1[2]
        t1.transform.rotation.w = q1[3]

        # -------------------------------------------------------------
        # 2. Transformation entre frame2 (parent) et frame3 (enfant)
        # -------------------------------------------------------------
        t2 = TransformStamped()
        t2.header.stamp = now
        t2.header.frame_id = "frame2"
        t2.child_frame_id = "frame3"

        # Translation personnalisée
        t2.transform.translation.x = 0.5
        t2.transform.translation.y = 0.0
        t2.transform.translation.z = 0.2

        # Rotation personnalisée (ex: Pitch de ~45 degrés / 0.785 rad)
        q2 = quaternion_from_euler(0.0, 0.785, 0.0)
        t2.transform.rotation.x = q2[0]
        t2.transform.rotation.y = q2[1]
        t2.transform.rotation.z = q2[2]
        t2.transform.rotation.w = q2[3]

        # Envoi de l'ensemble des transformations
        self.tf_broadcaster.sendTransform([t1, t2])


def main(args=None):
    rclpy.init(args=args)
    node = FixedFrameBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()