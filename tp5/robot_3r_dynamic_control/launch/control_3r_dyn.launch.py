from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("control_mode", default_value="pd_gravity"),
            DeclareLaunchArgument("kp", default_value="50.0"),
            DeclareLaunchArgument("kd", default_value="15.0"),
            DeclareLaunchArgument("traj_omega", default_value="0.8"),
            DeclareLaunchArgument("model_payload_m3_extra", default_value="0.0"),
            Node(
                package="robot_3r_dynamic_control",
                executable="controller_3r_node",
                parameters=[
                    {
                        "control_mode": LaunchConfiguration("control_mode"),
                        "kp": LaunchConfiguration("kp"),
                        "kd": LaunchConfiguration("kd"),
                        "traj_omega": LaunchConfiguration("traj_omega"),
                        "model_payload_m3_extra": LaunchConfiguration("model_payload_m3_extra"),
                    }
                ],
                output="screen",
            ),
        ]
    )