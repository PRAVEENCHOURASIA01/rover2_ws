from setuptools import find_packages, setup

package_name = 'rover_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='praveen',
    maintainer_email='pcodes007@gmail.com',
    description=(
        'Robot control nodes for the 4-wheel differential drive rover. '
        'Includes keyboard teleop, motion controller, '
        'sim/hardware robot interface, odometry and a MAVLink GCS bridge.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_teleop     = rover_control.keyboard_teleop:main',
            'motion_controller   = rover_control.motion_controller:main',
            'robot_interface_sim = rover_control.robot_interface_sim:main',
            'odometry_node       = rover_control.odometry_node:main',
            'robot_interface_hw  = rover_control.robot_interface_hw:main',
            'fake_lidar          = rover_control.fake_lidar:main',
            'mavlink_bridge      = rover_control.mavlink_bridge:main',
        ],
    },
)