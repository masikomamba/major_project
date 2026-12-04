"""Start Gazebo with our REPF B4 world and spawn a TurtleBot 4 on its dock.

Same approach as Project 1's ``room_hall_sim.launch.py``: we copy what
``turtlebot4_gz_bringup/turtlebot4_gz.launch.py`` does, but point Gazebo at
our own world. (The stock launch file overwrites GZ_SIM_RESOURCE_PATH, so it
cannot load a world stored anywhere else.) The default spawn pose is
``robot_spawn`` from ``config/b4_layout.yaml``, which is also the dock pose in
``config/stops.yaml``.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description."""
    pkg_tour = get_package_share_directory('tour_guide_tb4')
    pkg_tb4_gz = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_tb4_gui = get_package_share_directory('turtlebot4_gz_gui_plugins')
    pkg_tb4_desc = get_package_share_directory('turtlebot4_description')
    pkg_create_desc = get_package_share_directory('irobot_create_description')
    pkg_create_gz = get_package_share_directory('irobot_create_gz_bringup')
    pkg_create_plugins = get_package_share_directory('irobot_create_gz_plugins')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    arguments = [
        # Must match <world name='...'> in the .sdf (the sensor bridges use it).
        DeclareLaunchArgument('world', default_value='repf_b4',
                              description='World name (file worlds/<world>.sdf)'),
        DeclareLaunchArgument('model', default_value='standard',
                              choices=['standard', 'lite'], description='TurtleBot 4 model'),
        DeclareLaunchArgument('x', default_value='9.45', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='Spawn y (m)'),
        DeclareLaunchArgument('z', default_value='0.0', description='Spawn z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn heading (rad)'),
    ]

    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=':'.join([
            os.path.join(pkg_tour, 'worlds'),
            os.path.join(pkg_tb4_gz, 'worlds'),
            os.path.join(pkg_create_gz, 'worlds'),
            str(Path(pkg_tb4_desc).parent.resolve()),
            str(Path(pkg_create_desc).parent.resolve()),
        ]))
    gui_plugin_path = SetEnvironmentVariable(
        name='GZ_GUI_PLUGIN_PATH',
        value=':'.join([os.path.join(pkg_tb4_gui, 'lib'),
                        os.path.join(pkg_create_plugins, 'lib')]))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])]),
        launch_arguments=[('gz_args', [
            PathJoinSubstitution([pkg_tour, 'worlds', LaunchConfiguration('world')]),
            '.sdf -r -v 3 --gui-config ',
            PathJoinSubstitution([pkg_tb4_gz, 'gui', LaunchConfiguration('model'),
                                  'gui.config']),
        ])])

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
        output='screen', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg_tb4_gz, 'launch', 'turtlebot4_spawn.launch.py'])]),
        launch_arguments=[
            ('model', LaunchConfiguration('model')),
            ('rviz', 'false'),
            ('x', LaunchConfiguration('x')),
            ('y', LaunchConfiguration('y')),
            ('z', LaunchConfiguration('z')),
            ('yaw', LaunchConfiguration('yaw')),
        ])

    return LaunchDescription(
        arguments + [resource_path, gui_plugin_path, gazebo, clock_bridge, spawn])
