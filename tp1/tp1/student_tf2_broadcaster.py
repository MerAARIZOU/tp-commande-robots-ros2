import math
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def quaternion_from_euler(ai, aj, ak):
    """Convertit des angles RPY (Roll, Pitch, Yaw) en Quaternion [x, y, z, w]."""
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci, si = math.cos(ai), math.sin(ai)
    cj, sj = math.cos(aj), math.sin(aj)
    ck, sk = math.cos(ak), math.sin(ak)
    cc, cs, sc, ss = ci * ck, ci * sk, si * ck, si * sk

    q = np.empty((4,))
    q[0] = cj * sc - sj * cs
    q[1] = cj * ss + sj * cc
    q[2] = cj * cs - sj * sc
    q[3] = cj * cc + sj * ss
    return q


def rpy_to_matrix(roll, pitch, yaw):
    """Crée une matrice de rotation 4x4 à partir des angles RPY."""
    q = quaternion_from_euler(roll, pitch, yaw)
    x, y, z, w = q[0], q[1], q[2], q[3]

    R = np.array(
        [
            [
                1 - 2 * (y**2 + z**2),
                2 * (x * y - z * w),
                2 * (x * z + y * w),
            ],
            [
                2 * (x * y + z * w),
                1 - 2 * (x**2 + z**2),
                2 * (y * z - x * w),
            ],
            [
                2 * (x * z - y * w),
                2 * (y * z + x * w),
                1 - 2 * (x**2 + y**2),
            ],
        ]
    )

    T = np.eye(4)
    T[:3, :3] = R
    return T


def translation_matrix(x, y, z):
    """Crée une matrice de translation 4x4."""
    T = np.eye(4)
    T[0, 3] = x
    T[1, 3] = y
    T[2, 3] = z
    return T


def matrix_to_quaternion_and_translation(T):
    """Extrait le quaternion [x,y,z,w] et la translation [x,y,z] d'une matrice 4x4."""
    R = T[:3, :3]
    tr = np.trace(R)

    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (R[2, 1] - R[1, 2]) / S
        y = (R[0, 2] - R[2, 0]) / S
        z = (R[1, 0] - R[0, 1]) / S
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / S
        x = 0.25 * S
        y = (R[0, 1] + R[1, 0]) / S
        z = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / S
        x = (R[0, 1] + R[1, 0]) / S
        y = 0.25 * S
        z = (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / S
        x = (R[0, 2] + R[2, 0]) / S
        y = (R[1, 2] + R[2, 1]) / S
        z = 0.25 * S

    return (T[0, 3], T[1, 3], T[2, 3]), (x, y, z, w)


class StudentFrameBroadcaster(Node):

    def __init__(self):
        super().__init__("student_tf2_broadcaster")
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.broadcast_timer_callback)

    def broadcast_timer_callback(self):
        now = self.get_clock().now().to_msg()
        transforms = []

        # -----------------------------------------------------------------
        # 1. base -> robot (Extrinsèque selon les axes fixes de 'base')
        #    Translation Y=-1.0m, puis Rotation Z=1.5 rad
        # -----------------------------------------------------------------
        t_robot = TransformStamped()
        
        # -----------------------------------------------------------------
        # Votre Code ICI
        # -----------------------------------------------------------------

        transforms.append(t_robot)

        # -----------------------------------------------------------------
        # 2. base -> object (Extrinsèque selon les axes fixes de 'base')
        #    RotX(1.0) -> RotZ(0.5) -> TransX(2.0)
        # -----------------------------------------------------------------

        t_object = TransformStamped()

        # -----------------------------------------------------------------
        # Votre Code ICI
        # -----------------------------------------------------------------
        
        transforms.append(t_object)

        # -----------------------------------------------------------------
        # 3. base -> target (Intrinsèque selon les nouveaux axes obtenus)
        # Séquence : RotX(1.0) -> RotZ(0.5) -> TransY(-1.0)
        # -----------------------------------------------------------------
        

        t_target = TransformStamped()
        
        # -----------------------------------------------------------------
        # Votre Code ICI
        # -----------------------------------------------------------------

        transforms.append(t_target)

        # Publication des TF
        self.tf_broadcaster.sendTransform(transforms)


def main(args=None):
    rclpy.init(args=args)
    node = StudentFrameBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()