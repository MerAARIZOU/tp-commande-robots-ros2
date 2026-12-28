from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    payload_m3_extra = LaunchConfiguration("payload_m3_extra")
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("robot_3r_dynamics_sim"), "urdf", "robot_3r_dyn.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file]),
        value_type=str,
    )

    rviz_config = PathJoinSubstitution(
    [FindPackageShare("robot_3r_dynamics_sim"), "rviz", "robot_3r.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("payload_m3_extra", default_value="0.0"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="robot_3r_dynamics_sim",
                executable="plant_3r_node",
                parameters=[{"payload_m3_extra": payload_m3_extra}],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
            ),
        ]
    )