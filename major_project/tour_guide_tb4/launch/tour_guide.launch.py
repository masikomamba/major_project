r"""Run the whole tour guide: simulator or real robot, Nav2, the three layers, and RViz.

Usage::

    ros2 launch tour_guide_tb4 tour_guide.launch.py                    # Gazebo
    ros2 launch tour_guide_tb4 tour_guide.launch.py sim:=false \
        follower:=true tags:=true                                      # real robot
    ros2 launch tour_guide_tb4 tour_guide.launch.py voice:=true web:=true

Then start a tour::

    ros2 topic pub --once /tour/command std_msgs/String "data: 'start all 180'"

What starts:

* ``sim:=true``: Gazebo with REPF B4 and a TurtleBot 4 on its dock (b4_sim.launch.py)
* Nav2 localization (map_server + AMCL on the saved map) and navigation
* ``tour_controller``: planner (top layer) + tour state machine (middle layer)
* ``safety_layer``: Project 1 bump / teleop / escape behaviors under Nav2 (bottom layer)
* optional: ``voice_command`` (voice:=true), ``web_panel`` (web:=true),
  ``apriltag_ros`` on the OAK-D (tags:=true), RViz (rviz:=true)
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetParametersFromFile


def generate_launch_description():
    """Build the launch description."""
    pkg = get_package_share_directory('tour_guide_tb4')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    sim = LaunchConfiguration('sim')
    namespace = LaunchConfiguration('namespace')
    tour_params = PathJoinSubstitution([pkg, 'config', 'tour_params.yaml'])
    nav2_params = LaunchConfiguration('nav2_params')
    # Same Project 2 fix: the clock setting follows the sim switch.
    sim_time = {'use_sim_time': sim}
    # Our nodes listen to TF; with a namespace the TurtleBot 4 puts TF under it too.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    arguments = [
        DeclareLaunchArgument('sim', default_value='true', choices=['true', 'false'],
                              description='true for Gazebo, false for a real TurtleBot 4'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='Robot namespace (if the lab robot uses one)'),
        DeclareLaunchArgument(
            'map', default_value=PathJoinSubstitution([
                pkg, 'maps', IfElseSubstitution(sim, 'repf_b4.yaml', 'repf_b4_real.yaml')]),
            description='Saved map YAML for localization and tour planning'),
        DeclareLaunchArgument('nav2_params', default_value=PathJoinSubstitution(
                              [pkg, 'config', 'nav2.yaml']), description='Nav2 parameters'),
        DeclareLaunchArgument(
            'stops', default_value=PathJoinSubstitution([
                pkg, 'config', IfElseSubstitution(sim, 'stops.yaml', 'stops_real.yaml')]),
            description='Tour stops in the selected map frame'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('safety', default_value='true', choices=['true', 'false'],
                              description='Run the Project 1 safety layer under Nav2'),
        DeclareLaunchArgument('voice', default_value='false', choices=['true', 'false'],
                              description='Listen for "I have five minutes" (needs Vosk)'),
        DeclareLaunchArgument('web', default_value='false', choices=['true', 'false'],
                              description='Serve the tour control page'),
        DeclareLaunchArgument('web_port', default_value='',
                              description='Override the HTTP port in tour_params.yaml'),
        DeclareLaunchArgument('set_initial_pose', default_value=sim, choices=['true', 'false'],
                              description='Seed AMCL from the calibrated dock when docked'),
        DeclareLaunchArgument('tags', default_value='false', choices=['true', 'false'],
                              description='Run apriltag_ros and check the tag at each stop'),
        DeclareLaunchArgument('follower', default_value='false', choices=['true', 'false'],
                              description='Check the visitor is behind us before leaving a stop'),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([pkg, 'launch',
                                                             'b4_sim.launch.py'])]),
        condition=IfCondition(sim))

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([pkg_nav2, 'launch',
                                                             'localization_launch.py'])]),
        launch_arguments=[('namespace', namespace), ('map', LaunchConfiguration('map')),
                          ('use_sim_time', sim), ('params_file', nav2_params),
                          ('autostart', 'true')])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([pkg_nav2, 'launch',
                                                             'navigation_launch.py'])]),
        launch_arguments=[('namespace', namespace), ('use_sim_time', sim),
                          ('params_file', nav2_params), ('autostart', 'false')])

    tour_nodes = GroupAction([
        PushRosNamespace(namespace),
        Node(package='tour_guide_tb4', executable='tour_controller', name='tour_controller',
             output='screen', remappings=tf_remaps,
             parameters=[tour_params, sim_time, {
                 'map_yaml': LaunchConfiguration('map'),
                 'stops_file': LaunchConfiguration('stops'),
                 'set_initial_pose': LaunchConfiguration('set_initial_pose'),
                 'start_navigation_after_localization': True,
                 'tag_check': LaunchConfiguration('tags'),
                 'follower_check': LaunchConfiguration('follower'),
             }]),
        Node(package='tour_guide_tb4', executable='safety_layer', name='safety_layer',
             output='screen', remappings=tf_remaps, parameters=[
                 tour_params, sim_time,
                 {'base_bump_reflex': IfElseSubstitution(sim, 'false', 'true')}],
             condition=IfCondition(LaunchConfiguration('safety'))),
        Node(package='tour_guide_tb4', executable='voice_command', name='voice_command',
             output='screen', parameters=[tour_params],
             condition=IfCondition(LaunchConfiguration('voice'))),
        GroupAction(condition=IfCondition(LaunchConfiguration('web')), actions=[
            SetParametersFromFile(tour_params),
            SetParameter('port', LaunchConfiguration('web_port'),
                         condition=UnlessCondition(EqualsSubstitution(
                             LaunchConfiguration('web_port'), ''))),
            Node(package='tour_guide_tb4', executable='web_panel', name='web_panel',
                 output='screen'),
        ]),
        # AprilTags on the OAK-D's RGB preview stream (TurtleBot 4 default topics).
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag',
             output='screen',
             parameters=[PathJoinSubstitution([pkg, 'config', 'apriltag.yaml']), sim_time],
             remappings=[('image_rect', 'oakd/rgb/preview/image_raw'),
                         ('camera_info', 'oakd/rgb/preview/camera_info')],
             condition=IfCondition(LaunchConfiguration('tags'))),
    ])

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'tour_guide.rviz'])],
        parameters=[sim_time], remappings=tf_remaps,
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(arguments + [
        simulation,
        GroupAction([PushRosNamespace(namespace), localization]),
        GroupAction([PushRosNamespace(namespace), navigation]),
        tour_nodes, GroupAction([PushRosNamespace(namespace), rviz]),
    ])
