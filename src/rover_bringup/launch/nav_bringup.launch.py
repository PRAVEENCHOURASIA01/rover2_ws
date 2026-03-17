import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory("rover_description")
    pkg_bringup     = get_package_share_directory("rover_bringup")
    pkg_nav2        = get_package_share_directory("nav2_bringup")

    urdf_file   = os.path.join(pkg_description, "urdf",   "rover.urdf")
    map_file    = os.path.join(pkg_bringup,     "maps",   "map.yaml")
    nav2_params = os.path.join(pkg_bringup,     "config", "nav2_params.yaml")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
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

    motion_controller = Node(
        package="rover_control",
        executable="motion_controller",
        name="motion_controller",
        output="screen",
    )

    robot_interface_sim = Node(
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

    fake_lidar = Node(
        package="rover_control",
        executable="fake_lidar",
        name="fake_lidar",
        output="screen",
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "yaml_filename": map_file,
        }],
    )

    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": ["map_server"],
        }],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[nav2_params],
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, "launch", "navigation_launch.py")
        ),
        launch_arguments=[
            ("use_sim_time", "False"),
            ("params_file", nav2_params),
            ("autostart", "True"),
            ("use_composition", "False"),
        ],
    )

    return LaunchDescription([
        robot_state_publisher,
        motion_controller,
        robot_interface_sim,
        odometry_node,
        fake_lidar,
        map_server,
        map_lifecycle,
        amcl,
        nav2,
    ])