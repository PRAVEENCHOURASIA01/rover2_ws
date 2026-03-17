import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory("rover_description")

    urdf_file = os.path.join(pkg_description, "urdf", "rover.urdf")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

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

    robot_interface_sim_node = Node(
        package="rover_control",
        executable="robot_interface_sim",
        name="robot_interface_sim",
        output="screen",
    )

    odometry_node = Node(
        package="rover_control",
        executable="odometry_node",
        name="odometry_node",
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher_node,
        motion_controller_node,
        robot_interface_sim_node,
        odometry_node,
    ])