"""Make a real map of REPF B4 with SLAM Toolbox.

Our sim map is a guess of the room. On the real robot, run this, drive around
slowly with the keyboard, then save the map::

    ros2 launch tour_guide_tb4 slam_mapping.launch.py               # real robot
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
    ros2 run nav2_map_server map_saver_cli -f ~/maps/repf_b4_real

Then measure where the dock is on that map (RViz "Publish Point" on the
robot while docked), update ``home``/``dock`` and the stop poses in
``config/stops.yaml``, and launch the tour with ``map:=$HOME/maps/repf_b4_real.yaml``.

``sim:=true`` runs the same thing in Gazebo, to practice.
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
    pkg = get_package_share_directory('tour_guide_tb4')
    pkg_slam = get_package_share_directory('slam_toolbox')
    sim = LaunchConfiguration('sim')

    arguments = [
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([pkg, 'launch',
                                                             'b4_sim.launch.py'])]),
        condition=IfCondition(sim))

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([pkg_slam, 'launch',
                                                             'online_async_launch.py'])]),
        launch_arguments=[('use_sim_time', sim),
                          ('slam_params_file', PathJoinSubstitution([pkg, 'config',
                                                                     'slam.yaml']))])

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'tour_guide.rviz'])],
        parameters=[{'use_sim_time': sim}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(arguments + [simulation, slam, rviz])
