import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory("rover_description")

    urdf_file = os.path.join(pkg_description, "urdf", "rover.urdf")
    rviz_file = os.path.join(pkg_description, "rviz",  "rover.rviz")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    use_rviz_arg = DeclareLaunchArgument(
        name="use_rviz",
        default_value="false",
        description="Set true to enable RViz (only on machines with display)",
    )
    use_rviz = LaunchConfiguration("use_rviz")

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": False,
            "publish_frequency": 50.0,
        }],
    )

    motion_controller_node = Node(
        package="rover_control",
        executable="motion_controller",
        name="motion_controller",
        output="screen",
    )

    robot_interface_hw_node = Node(
        package="rover_control",
        executable="robot_interface_hw",
        name="robot_interface_hw",
        output="screen",
    )

    odometry_node = Node(
        package="rover_control",
        executable="odometry_node",
        name="odometry_node",
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_file],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        use_rviz_arg,
        robot_state_publisher_node,
        motion_controller_node,
        robot_interface_hw_node,
        odometry_node,
        rviz_node,
    ])