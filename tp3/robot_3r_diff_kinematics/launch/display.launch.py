import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _generate_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory('robot_3r_diff_kinematics')
    description_pkg_share = get_package_share_directory('robot_3r_description')

    model_path = LaunchConfiguration('model').perform(context)
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    ee_frame = LaunchConfiguration('ee_frame').perform(context)
    kp = LaunchConfiguration('kp').perform(context)
    singularity_eps = LaunchConfiguration('singularity_eps').perform(context)
    singularity_warn_threshold = LaunchConfiguration('singularity_warn_threshold').perform(context)
    max_dq_step = LaunchConfiguration('max_dq_step').perform(context)

    if model_path.endswith('.xacro'):
        robot_description = subprocess.check_output(['xacro', model_path]).decode('utf-8')
    else:
        with open(model_path, 'r', encoding='utf-8') as f:
            robot_description = f.read()

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    interactive_node = Node(
        package='robot_3r_diff_kinematics',
        executable='interactive_node',
        name='interactive_node',
        output='screen',
        parameters=[{
            'ee_frame': ee_frame,
            'q_init': [0.0, 0.0, 0.0],
            'kp': float(kp),
            'singularity_eps': float(singularity_eps),
            'singularity_warn_threshold': float(singularity_warn_threshold),
            'max_dq_step': float(max_dq_step),
        }],
    )

    rviz_args = ['-d', rviz_config] if os.path.exists(rviz_config) else []
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=rviz_args,
        output='screen',
    )

    return [rsp_node, interactive_node, rviz_node]


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_3r_diff_kinematics')
    description_pkg_share = get_package_share_directory('robot_3r_description')

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=os.path.join(description_pkg_share, 'urdf', 'robot_3r.urdf.xacro'),
            description='Chemin vers le fichier URDF ou Xacro du bras 3R',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(pkg_share, 'rviz', 'robot_3r_tp3.rviz'),
            description='Chemin optionnel vers la configuration RViz2',
        ),
        DeclareLaunchArgument(
            'ee_frame',
            default_value='ee_link',
            description='Nom du repère TF2 de l effecteur terminal',
        ),
        DeclareLaunchArgument(
            'kp',
            default_value='5.0',
            description='Gain proportionnel de commande en vitesse',
        ),
        DeclareLaunchArgument(
            'singularity_eps',
            default_value='1e-8',
            description='Seuil minimal de det(J) avant régularisation de sécurité',
        ),
        DeclareLaunchArgument(
            'singularity_warn_threshold',
            default_value='0.01',
            description='Seuil de |det(J)| pour passer l affichage en rouge',
        ),
        DeclareLaunchArgument(
            'max_dq_step',
            default_value='0.5',
            description='Pas articulaire maximal par itération (rad)',
        ),
        OpaqueFunction(function=_generate_nodes),
    ])