import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np


class DHForwardKinematicsNode(Node):

  def __init__(self):
    super().__init__('robot_3r_fk_node')

    # Longueurs des segments
    self.L0 = 0.1
    self.L1 = 0.3
    self.L2 = 0.4
    self.L3 = 0.3

    # Abonnement au topic /joint_states pour récupérer les q_i en direct
    self.subscription = self.create_subscription(
        JointState, '/joint_states', self.joint_state_callback, 10
    )
    self.get_logger().info(
        'Nœud MGD DH démarré, en attente des /joint_states...'
    )

  def dh_matrix(self, theta, d, a, alpha):
    """Calcule la matrice de transformation homogène standard de Denavit-Hartenberg."""
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    #complétez ICI
    T = np.array([ ])
    return T

  def joint_state_callback(self, msg):
    # Dictionnaire temporaire pour associer chaque nom de joint à sa position (angle)
    joint_positions = dict(zip(msg.name, msg.position))

    # Récupération sécurisée de q1, q2, q3 (adaptez les noms selon votre URDF si besoin)
    try:
      q1 = joint_positions.get('joint1', 0.0)
      q2 = joint_positions.get('joint2', 0.0)
      q3 = joint_positions.get('joint3', 0.0)
    except KeyError:
      return

    # Calcul du MGD avec vos matrices DH
    #VOTRE CODE ICI#

    # Transformation globale
    #VOTRE CODE ICI#
    T0_EE = []
    position = T0_EE[:3, 3]
    orientation = T0_EE[:3, :3]

    # Affichage dans la console ROS 2
    self.get_logger().info(
        f'EE Position -> X: {position[0]:.3f} | Y: {position[1]:.3f} | Z:'f' {position[2]:.3f}',
        throttle_duration_sec=1.0,  # Évite de spammer la console (1 affichage/sec max)
    )


def main(args=None):
  rclpy.init(args=args)
  node = DHForwardKinematicsNode()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()