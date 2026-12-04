"""Run the whole project: simulator or real robot, reactive controller, mapper and RViz.

Usage::

    ros2 launch reactive_tb4 reactive_tb4.launch.py              # Default: simulation
    ros2 launch reactive_tb4 reactive_tb4.launch.py sim:=false   # Real Robot Execution
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description."""
    pkg = get_package_share_directory('reactive_tb4')
    params = PathJoinSubstitution([pkg, 'config', 'reactive_params.yaml'])
    
    # FIX 1: Dynamically map use_sim_time to match the 'sim' launch argument.
    # When sim:=false on a real robot, use_sim_time will automatically evaluate to False.
    sim_time = {'use_sim_time': LaunchConfiguration('sim')}

    arguments = [
        DeclareLaunchArgument('sim', default_value='true', choices=['true', 'false'],
                              description='Set to true for Gazebo, false for a real TurtleBot 4'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Open RViz showing the map and scan'),
        DeclareLaunchArgument('x', default_value='2.286', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='1.524', description='Spawn y (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn heading (rad)'),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg, 'launch', 'room_hall_sim.launch.py'])]),
        launch_arguments=[('x', LaunchConfiguration('x')),
                          ('y', LaunchConfiguration('y')),
                          ('yaw', LaunchConfiguration('yaw'))],
        condition=IfCondition(LaunchConfiguration('sim')))

    controller = Node(
        package='reactive_tb4', executable='reactive_controller',
        name='reactive_controller', output='screen', parameters=[params, sim_time])

    # FIX 2: Remap common simulated topics if your mapper or controller 
    # explicitly look for simulation-specific prefixes, ensuring they read from true odom.
    mapper = Node(
        package='reactive_tb4', executable='occupancy_mapper',
        name='occupancy_mapper', output='screen', 
        parameters=[params, sim_time])

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'reactive_tb4.rviz'])],
        parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(arguments + [simulation, controller, mapper, rviz])
