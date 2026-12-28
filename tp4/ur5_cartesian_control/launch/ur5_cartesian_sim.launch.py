from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_ur_type = DeclareLaunchArgument(
        "ur_type",
        default_value="ur5",
        description="Type de robot Universal Robots (par defaut: ur5)",
    )

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Utiliser l'horloge de simulation (false pour RViz2 seul)",
    )

    urdf_file = PathJoinSubstitution(
        [
            FindPackageShare("ur_description"),
            "urdf",
            "ur.urdf.xacro",
        ]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            urdf_file,
            " ur_type:=",
            ur_type,
            " name:=ur5",
        ]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "robot_description": robot_description_content,
            }
        ],
    )

    rviz_config = PathJoinSubstitution(
        [
            FindPackageShare("ur5_cartesian_control"),
            "rviz",
            "ur5_cartesian.rviz",
        ]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    cartesian_node = Node(
        package="ur5_cartesian_control",
        executable="cartesian_trajectory_node",
        name="cartesian_trajectory_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            declare_ur_type,
            declare_use_sim_time,
            robot_state_publisher,
            rviz_node,
            cartesian_node,
        ]
    )