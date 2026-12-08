"""ROS 2 node for the tour: the planner plus the tour state machine on a real robot.

This is the glue between ROS and :mod:`tour_guide_tb4.tour_logic`. It
implements :class:`~tour_guide_tb4.tour_logic.TourRobot` with:

* Nav2 ``navigate_to_pose`` to drive to each stop, and Nav2 ``spin`` to
  look around for an AprilTag,
* the Create 3 ``undock`` / ``dock`` actions,
* TF (``map`` -> ``base_link``) for where the robot is,
* espeak (through :class:`~tour_guide_tb4.speaker.Speaker`) for talking,
* ``detections`` from apriltag_ros for the tag check, and ``scan`` for the
  "is the visitor still following" check,
* ``safety/active_behavior`` from the safety layer, so the leg timer stops
  while the bump layer or a human has the wheels.

Operator interface::

    ros2 topic pub --once /tour/command std_msgs/String "data: 'start all 180'"
    ros2 service call /tour/pause std_srvs/srv/Trigger     (also resume, skip, end, start)
    ros2 topic echo /tour/status
"""

import json
import math
import os
from typing import Optional

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration, Time as TimeMsg
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from reactive_tb4.geometry_utils import yaw_from_quaternion
from tour_guide_tb4 import speed_log
from tour_guide_tb4.commands import Command, parse_command
from tour_guide_tb4.detour import DetourLeg
from tour_guide_tb4.follower import FollowerParams, nearest_follower
from tour_guide_tb4.grid_map import GridMap
from tour_guide_tb4.planner import TourPlanner
from tour_guide_tb4.safety import OVERRIDE_BEHAVIORS
from tour_guide_tb4.speaker import Speaker
from tour_guide_tb4.stops import load_stops, Pose2D
from tour_guide_tb4.tour_logic import (
    ACTIVE, FAILED, IDLE_STATUS, SUCCEEDED, TourConfig, TourController, TourRobot)

try:  # The AprilTag check is optional; the rest works without apriltag_msgs.
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:  # pragma: no cover
    AprilTagDetectionArray = None


class ActionRunner:
    """Send one goal at a time to an action server and remember how it went."""

    def __init__(self, node: Node, action_type, name: str):
        """Create the action client."""
        self._node = node
        self._client = ActionClient(node, action_type, name)
        self._name = name
        self._handle = None
        self._token = 0
        self._handle_token = None
        self._after_cancel = None
        self.status = IDLE_STATUS

    def ready(self) -> bool:
        """Return True if the action server is up."""
        return self._client.server_is_ready()

    def send(self, goal) -> None:
        """Send a goal; any earlier goal's result is ignored from now on."""
        self._token += 1
        self._after_cancel = None
        token = self._token
        if not self._client.server_is_ready():
            self._node.get_logger().warn(f'{self._name} action server is not available')
            self.status = FAILED
            return
        self.status = ACTIVE
        self._client.send_goal_async(goal).add_done_callback(
            lambda future: self._on_accepted(future, token))

    def _on_accepted(self, future, token: int) -> None:
        handle = future.result()
        if token != self._token:
            if handle.accepted:
                handle.cancel_goal_async()   # we already moved on
            return
        if not handle.accepted:
            self._node.get_logger().warn(f'{self._name} goal was rejected')
            self.status = FAILED
            return
        self._handle = handle
        self._handle_token = token
        handle.get_result_async().add_done_callback(
            lambda result: self._on_result(result, token))

    def _on_result(self, future, token: int) -> None:
        if token != self._token:
            return
        self._handle = None
        status = future.result().status
        self.status = SUCCEEDED if status == GoalStatus.STATUS_SUCCEEDED else FAILED
        callback, self._after_cancel = self._after_cancel, None
        if callback is not None and status == GoalStatus.STATUS_CANCELED:
            callback()

    @property
    def interrupting(self):
        """Whether an accepted goal is stopping before a replacement goal."""
        return self._after_cancel is not None

    def interrupt(self, after_cancel):
        """Wait for the canceled result before another behavior can command the base."""
        if (self._handle is None or self._handle_token != self._token
                or self.status != ACTIVE or self.interrupting):
            return False
        token = self._token
        self._after_cancel = after_cancel

        def acknowledged(future):
            if token == self._token and self.interrupting:
                if future.exception() is not None or not future.result().goals_canceling:
                    self._after_cancel = None
                    self._node.get_logger().warn('Nav2 did not accept the bumper interruption.')

        self._handle.cancel_goal_async().add_done_callback(acknowledged)
        return True

    def cancel(self) -> None:
        """Cancel the current goal (if any)."""
        self._token += 1
        self._after_cancel = None
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None
        self.status = IDLE_STATUS


class RosTourRobot(TourRobot):
    """The real (or simulated) TurtleBot 4, seen through ROS."""

    def __init__(self, node: 'TourGuideNode'):
        """Set up action clients and subscriptions."""
        self._node = node
        p = node.param
        self._nav = ActionRunner(node, NavigateToPose, 'navigate_to_pose')
        self._leg = DetourLeg(self._nav, self._send_nav_pose, node.get_logger().info,
                              self.now, self._send_bumper_backup)
        self._detour_point = None
        self._spin = ActionRunner(node, Spin, 'spin')
        self._dock = ActionRunner(node, Dock, 'dock')
        self._undock = ActionRunner(node, Undock, 'undock')
        self._dock_runner = self._undock
        self._relocalize_client = node.create_client(Empty, 'request_nomotion_update')
        self._speaker = Speaker(p('speech_command'), p('speech_wpm'), p('speech_enabled'))
        if p('speech_enabled') and not self._speaker.available:
            node.get_logger().warn('espeak not found: speech is timed but silent')
        self._speech_pub = node.create_publisher(String, 'tour/speech', 10)
        self._speaking_pub = node.create_publisher(Bool, 'tour/speaking', 10)

        self._docked: Optional[bool] = None
        self._scan: Optional[LaserScan] = None
        self._last_scan_time: Optional[Time] = None
        self._laser_yaw: Optional[float] = None
        self._tag_seen = {}
        self._override_time: Optional[Time] = None
        self._follower = FollowerParams(max_distance=p('follower_distance'))

        node.create_subscription(DockStatus, 'dock_status', self._on_dock,
                                 qos_profile_sensor_data)
        node.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        node.create_subscription(String, 'safety/active_behavior', self._on_safety, 10)
        node.create_subscription(TimeMsg, 'safety/held_bumper', self._on_bumper, 1)
        node.create_subscription(PointStamped, 'safety/detour_point', self._on_detour, 1)
        if AprilTagDetectionArray is not None:
            node.create_subscription(AprilTagDetectionArray, p('tag_topic'), self._on_tags, 10)
        elif p('tag_check'):
            node.get_logger().warn('apriltag_msgs is not installed: tag check disabled')

    # ------------------------------------------------------------ callbacks
    def _on_dock(self, msg: DockStatus) -> None:
        self._docked = msg.is_docked

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg
        self._last_scan_time = self._node.get_clock().now()
        if self._laser_yaw is None:
            self._laser_yaw = self._node.lookup_yaw(self._node.param('base_frame'),
                                                    msg.header.frame_id)

    def has_recent_scan(self) -> bool:
        """Report whether this controller received a lidar scan in the last two seconds."""
        return 0.0 <= self._age(self._last_scan_time) <= 2.0

    def _on_safety(self, msg: String) -> None:
        if msg.data in OVERRIDE_BEHAVIORS:
            self._detour_point = None
        if msg.data == 'halt':
            # Sustained contact can last forever. Let the normal leg retry/skip timer run.
            self._override_time = None
        elif msg.data in OVERRIDE_BEHAVIORS:
            self._override_time = self._node.get_clock().now()

    def _on_bumper(self, msg: TimeMsg) -> None:
        """Forward the eligible press identifier, or zero on withdrawal."""
        self._leg.contact_report(msg.sec * 1_000_000_000 + msg.nanosec)

    def _on_tags(self, msg) -> None:
        now = self._node.get_clock().now()
        for detection in msg.detections:
            self._tag_seen[int(detection.id)] = now

    def _age(self, stamp: Optional[Time]) -> float:
        if stamp is None:
            return math.inf
        return (self._node.get_clock().now() - stamp).nanoseconds * 1e-9

    # ------------------------------------------------------- TourRobot API
    def now(self) -> float:
        """Return ROS time in seconds (simulation time in Gazebo)."""
        return self._node.get_clock().now().nanoseconds * 1e-9

    def pose(self) -> Optional[Pose2D]:
        """Return the robot pose in the map frame from TF."""
        return self._node.lookup_pose()

    def is_docked(self) -> Optional[bool]:
        """Return the Create 3 dock status."""
        return self._docked

    def start_undock(self) -> None:
        """Send the Create 3 undock action."""
        self._dock_runner = self._undock
        self._undock.send(Undock.Goal())

    def start_dock(self) -> None:
        """Send the Create 3 dock action."""
        self._dock_runner = self._dock
        self._dock.send(Dock.Goal())

    def cancel_undock(self) -> None:
        """Cancel the Create 3 undock goal."""
        self._undock.cancel()

    def dock_status(self) -> str:
        """Return the status of the last dock or undock."""
        return self._dock_runner.status

    def navigate(self, pose: Pose2D) -> None:
        """Start a tour leg to an exhibit or home."""
        self._detour_point = None
        self._leg.start(pose, self.now())

    def _on_detour(self, msg: PointStamped) -> None:
        """Keep one scan-stamped opening while odometry TF catches up."""
        if (self._nav.status != ACTIVE or self._leg.via or self.override_active()
                or msg.header.frame_id != self._node.param('base_frame')):
            return
        if self._detour_point is None:
            self._detour_point = msg

    def _try_detour(self):
        """Fix the opening in the map at scan time even if the robot has since turned."""
        msg = self._detour_point
        if msg is None:
            return
        stamp = Time.from_msg(msg.header.stamp, clock_type=self._node.get_clock().clock_type)
        if self.override_active() or not 0 <= self._age(stamp) < 1.0:
            self._detour_point = None
            return
        try:
            tf = self._node._tf_buffer.lookup_transform(
                self._node.param('map_frame'), msg.header.frame_id, stamp).transform
        except TransformException:
            return
        self._detour_point = None
        q = tf.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        origin = Pose2D(tf.translation.x, tf.translation.y, yaw)
        dx, dy = msg.point.x, msg.point.y
        waypoint = Pose2D(origin.x + dx * math.cos(yaw) - dy * math.sin(yaw),
                          origin.y + dx * math.sin(yaw) + dy * math.cos(yaw),
                          yaw + math.atan2(dy, dx))
        self._leg.suggest(origin, waypoint, stamp.nanoseconds * 1e-9, self.now())

    def _send_bumper_backup(self, pose):
        """Use Nav2's collision-checked backup as the entire temporary maneuver."""
        self._send_nav_pose(pose, self._node.param('bumper_behavior_tree'))

    def _send_nav_pose(self, pose, tree=None):
        """Send a goal with an explicit tree on the existing navigation action client."""
        goal = NavigateToPose.Goal()
        goal.pose = self._node.pose_stamped(pose)
        goal.behavior_tree = self._node.param('tour_behavior_tree') if tree is None else tree
        tree = goal.behavior_tree or 'Nav2 default'
        self._node.get_logger().info(f'Requesting NavigateToPose with behavior tree: {tree}')
        self._nav.send(goal)

    def cancel_navigation(self) -> None:
        """Cancel the Nav2 goal."""
        self._detour_point = None
        self._leg.cancel()

    def nav_status(self) -> str:
        """Return the status of the Nav2 goal."""
        self._try_detour()
        return self._leg.status(self.now())

    def say(self, text: str) -> None:
        """Speak and also publish the text (for logs and the web page)."""
        self._node.get_logger().info(f'Saying: {text}')
        self._speech_pub.publish(String(data=text))
        self._speaker.say(text)

    def stop_speaking(self) -> None:
        """Stop talking."""
        self._speaker.stop()

    def is_speaking(self) -> bool:
        """Return True while speech is playing."""
        return self._speaker.is_speaking()

    def publish_speaking(self) -> None:
        """Tell the voice node when we are talking, so it ignores our own voice."""
        self._speaking_pub.publish(Bool(data=self._speaker.is_speaking()))

    def tag_visible(self, tag_id: int) -> bool:
        """Return True if apriltag_ros saw this tag in the last half second."""
        return self._age(self._tag_seen.get(int(tag_id))) < self._node.param('tag_max_age')

    def start_spin(self, angle: float) -> None:
        """Turn in place with Nav2's spin behavior."""
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        goal.time_allowance = Duration(sec=10)
        self._spin.send(goal)

    def spin_status(self) -> str:
        """Return the status of the spin."""
        return self._spin.status

    def cancel_spin(self) -> None:
        """Stop spinning."""
        self._spin.cancel()

    def relocalize(self) -> None:
        """Ask AMCL for a few fresh updates without moving."""
        if not self._relocalize_client.service_is_ready():
            self._node.get_logger().warn('AMCL request_nomotion_update is not available')
            return
        for _ in range(3):
            self._relocalize_client.call_async(Empty.Request())

    def follower_distance(self) -> Optional[float]:
        """Return how far back the visitor is, or None if nobody is behind us."""
        scan = self._scan
        if scan is None:
            return 0.0   # no lidar: do not hold the tour hostage
        laser_yaw = self._laser_yaw if self._laser_yaw is not None else \
            self._node.param('laser_yaw_fallback')
        return nearest_follower(scan.ranges, scan.angle_min, scan.angle_increment,
                                scan.range_min, scan.range_max, laser_yaw, self._follower)

    def override_active(self) -> bool:
        """Return True if the safety layer or teleop drove in the last half second."""
        return self._age(self._override_time) < 0.5


class TourGuideNode(Node):
    """Owns the planner, the tour state machine and the operator interface."""

    def __init__(self):
        """Load the map and stops, build the planner, and start the timers."""
        super().__init__('tour_controller')
        share = get_package_share_directory('tour_guide_tb4')
        self._declare_parameters(share)
        p = self.param
        map_yaml = os.path.expanduser(p('map_yaml')) or \
            os.path.join(share, 'maps', 'repf_b4.yaml')
        stops_path = os.path.expanduser(p('stops_file')) or \
            os.path.join(share, 'config', 'stops.yaml')
        self.get_logger().info(f'Map: {map_yaml}  Stops: {stops_path}')

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        stops = load_stops(stops_path)
        self.planner = TourPlanner(
            GridMap.from_yaml(map_yaml), stops, robot_radius=p('robot_radius'),
            speed=p('speed'), turn_overhead=p('turn_overhead'),
            plan_resolution=p('plan_resolution'))
        self._leg_source = 'sim' if p('use_sim_time') else 'real'
        self._leg_log = os.path.expanduser(p('leg_log_path'))
        if p('use_logged_speed'):
            measured = speed_log.estimate_speed(
                speed_log.load_legs(self._leg_log, self._leg_source), p('turn_overhead'))
            if measured:
                self.planner.set_speed(measured)
                self.get_logger().info(f'Using logged average speed {measured:.3f} m/s')

        config = TourConfig(
            retries=p('retries'), leg_timeout_factor=p('leg_timeout_factor'),
            leg_timeout_padding=p('leg_timeout_padding'),
            undock_at_start=p('undock_at_start'), dock_at_end=p('dock_at_end'),
            replan_every_stop=p('replan_every_stop'),
            late_short_scripts=p('late_short_scripts'),
            tag_check=p('tag_check') and AprilTagDetectionArray is not None,
            tag_wait=p('tag_wait'), skip_if_tag_missing=p('skip_if_tag_missing'),
            follower_check=p('follower_check'), follower_max_wait=p('follower_max_wait'))
        self.robot = RosTourRobot(self)
        self.tour = TourController(self.planner, self.robot, config,
                                   on_event=self._on_event, on_leg=self._on_leg)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, 'tour/status', 10)
        self._reply_pub = self.create_publisher(String, 'tour/reply', 10)
        self._marker_pub = self.create_publisher(MarkerArray, 'tour/markers', latched)
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(String, 'tour/command', self._on_command, 10)
        for kind in ('start', 'pause', 'resume', 'skip', 'end'):
            self.create_service(Trigger, f'tour/{kind}',
                                lambda req, res, kind=kind: self._on_trigger(kind, res))

        self._last_marker_key = None
        self.create_timer(1.0 / p('rate'), self._step)
        self.create_timer(0.5, self._publish_status)
        if p('set_initial_pose'):
            self._pose_timer = self.create_timer(3.0, self._maybe_set_initial_pose)
        self._navigation_wait = ''
        if p('start_navigation_after_localization'):
            self.tour.navigation_startup = ACTIVE
            self._navigation_wait = 'Waiting for the robot pose in the map frame.'
            self.get_logger().info(self._navigation_wait)
            self._nav_manager = self.create_client(
                ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes')
            self._nav_timer = self.create_timer(1.0, self._maybe_start_navigation)
        self.get_logger().info('Tour guide ready. Full tour: ' + self.planner.plan().summary())
        self._publish_markers()

    # ---------------------------------------------------------------- setup
    def _declare_parameters(self, share: str) -> None:
        defaults = {
            'tour_behavior_tree': os.path.join(share, 'behavior_trees', 'tour_recovery.xml'),
            'bumper_behavior_tree': os.path.join(share, 'behavior_trees', 'bumper_backup.xml'),
            'map_yaml': '',                 # '' = the package's maps/repf_b4.yaml
            'stops_file': '',               # '' = the package's config/stops.yaml
            'rate': 5.0,                    # Hz for the state machine
            'robot_radius': 0.22,           # m to grow obstacles by for planning
            'speed': 0.2,                   # m/s average speed guess
            'turn_overhead': 5.0,           # s per leg for turning
            'plan_resolution': 0.10,        # m
            'retries': 1,
            'leg_timeout_factor': 2.0,
            'leg_timeout_padding': 20.0,
            'undock_at_start': True,
            'dock_at_end': True,
            'replan_every_stop': True,
            'late_short_scripts': True,
            'default_time_limit': 0.0,      # s for the start service; 0 = no limit
            'tag_check': False,
            'tag_topic': 'detections',
            'tag_wait': 2.0,
            'tag_max_age': 0.5,
            'skip_if_tag_missing': False,
            'follower_check': False,
            'follower_distance': 2.0,
            'follower_max_wait': 20.0,
            'speech_enabled': True,
            'speech_command': 'espeak',
            'speech_wpm': 130,
            'set_initial_pose': True,       # tell AMCL we start on the dock
            'start_navigation_after_localization': False,  # enabled by tour_guide.launch.py
            'leg_log_path': speed_log.DEFAULT_PATH,
            'use_logged_speed': False,
            'map_frame': 'map',
            'base_frame': 'base_link',
            'laser_yaw_fallback': math.pi / 2.0,
        }
        for name, value in defaults.items():
            if not self.has_parameter(name):
                self.declare_parameter(name, value)

    def param(self, name: str):
        """Return a parameter value."""
        return self.get_parameter(name).value

    # -------------------------------------------------------------- helpers
    def lookup_pose(self) -> Optional[Pose2D]:
        """Return base_link's pose in the map frame, or None."""
        try:
            tf = self._tf_buffer.lookup_transform(self.param('map_frame'),
                                                  self.param('base_frame'), Time())
        except TransformException as error:
            self._pose_tf_error = str(error)
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        return Pose2D(t.x, t.y, yaw_from_quaternion(r.x, r.y, r.z, r.w))

    def lookup_yaw(self, target: str, source: str) -> Optional[float]:
        """Return the yaw of frame ``source`` in frame ``target``, or None."""
        try:
            tf = self._tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        r = tf.transform.rotation
        return yaw_from_quaternion(r.x, r.y, r.z, r.w)

    def pose_stamped(self, pose: Pose2D) -> PoseStamped:
        """Build a PoseStamped in the map frame."""
        msg = PoseStamped()
        msg.header.frame_id = self.param('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
        msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
        return msg

    def _maybe_set_initial_pose(self) -> None:
        """Tell AMCL the robot starts on its dock, until localization is up."""
        if self.lookup_pose() is not None:
            self._pose_timer.cancel()
            return
        if self.robot.is_docked() is not True:
            return
        if not self._initial_pose_pub.get_subscription_count():
            return
        dock = self.planner.stops_file.dock
        msg = PoseWithCovarianceStamped()
        stamped = self.pose_stamped(dock)
        msg.header = stamped.header
        msg.pose.pose = stamped.pose
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self._initial_pose_pub.publish(msg)
        self.get_logger().info(f'Sent dock pose ({dock.x:.2f}, {dock.y:.2f}) to AMCL',
                               throttle_duration_sec=15.0)

    def _maybe_start_navigation(self) -> None:
        """Activate navigation once the global costmap can locate the robot."""
        if self.lookup_pose() is None:
            if self.robot.has_recent_scan():
                self._navigation_wait = (
                    f'Lidar scans received. Waiting for TF: {self._pose_tf_error}. '
                    'Check that AMCL is active and received the pose in the map frame.')
            elif self.robot.is_docked() is True:
                self._navigation_wait = 'Robot is docked and no recent lidar scan has arrived.'
                if self.tour.config.undock_at_start and not self.tour.active:
                    self._navigation_wait += ' Use Start to undock in clear space.'
            else:
                self._navigation_wait = (
                    f'No recent lidar scan on {self.resolve_topic_name("scan")}. '
                    'Check the lidar and robot namespace.')
            return
        if not self._nav_manager.service_is_ready():
            self._navigation_wait = 'Waiting for the Nav2 navigation lifecycle manager.'
            self.get_logger().warn(self._navigation_wait, throttle_duration_sec=15.0)
            return
        self._nav_timer.cancel()
        self._navigation_wait = 'Nav2 is activating its navigation nodes.'
        self.get_logger().info(self._navigation_wait)
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        self._nav_manager.call_async(request).add_done_callback(self._on_navigation_started)

    def _on_navigation_started(self, future) -> None:
        if future.exception() is None and future.result().success:
            self.tour.navigation_startup = SUCCEEDED
            self._navigation_wait = ''
            self.get_logger().info('Navigation active. Ready to start a tour.')
        else:
            self.tour.navigation_startup = FAILED
            self._navigation_wait = 'Nav2 startup failed. Check the lifecycle manager log.'
            self.get_logger().error(self._navigation_wait)

    # ------------------------------------------------------------ callbacks
    def _on_event(self, text: str) -> None:
        self.get_logger().info(text)

    def _on_leg(self, start: str, end: str, distance: float, planned: float,
                actual: float) -> None:
        leg = speed_log.Leg(self.robot.now(), self._leg_source, start, end, distance,
                            planned, actual)
        try:
            speed_log.append_leg(self._leg_log, leg)
        except OSError as error:
            self.get_logger().warn(f'Could not log leg time: {error}')

    def _apply(self, command: Command) -> str:
        if (command.kind == 'start' and not self.tour.active and self.tour.config.undock_at_start
                and self.robot.is_docked() is None):
            reply = 'Cannot start. Waiting for the Create 3 dock_status message.'
        elif (command.kind == 'start' and self._navigation_wait and not self.tour.active
                and not (self.tour.navigation_startup == ACTIVE
                         and self.tour.config.undock_at_start and self.robot.is_docked() is True)):
            reply = 'Cannot start. ' + self._navigation_wait
        else:
            reply = self.tour.handle(command)
        self.get_logger().info(f'[{command.to_text()}] {reply}')
        self._reply_pub.publish(String(data=reply))
        self._publish_status()
        return reply

    def _on_command(self, msg: String) -> None:
        try:
            command = parse_command(msg.data)
        except ValueError as error:
            self._reply_pub.publish(String(data=f'Error: {error}'))
            self.get_logger().warn(f'Bad command "{msg.data}": {error}')
            return
        self._apply(command)

    def _on_trigger(self, kind: str, response):
        limit = self.param('default_time_limit')
        command = Command(kind, None, limit if kind == 'start' and limit > 0 else None)
        response.message = self._apply(command)
        refusals = ('Error', 'Nothing', 'Not', 'No ', 'A tour', 'Cannot')
        response.success = not response.message.startswith(refusals)
        return response

    def _step(self) -> None:
        self.tour.step()
        self.robot.publish_speaking()
        self._publish_markers()

    def _publish_status(self) -> None:
        status = self.tour.status()
        status['navigation_wait'] = self._navigation_wait
        self._status_pub.publish(String(data=json.dumps(status)))

    def _publish_markers(self) -> None:
        """Show the stops and the planned route in RViz (only when they change)."""
        status = self.tour.status()
        key = (tuple(status['remaining']), tuple(status['visited']),
               tuple(status['skipped']), status['state'] == 'idle')
        if key == self._last_marker_key:
            return
        self._last_marker_key = key
        frame = self.param('map_frame')
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, stop in enumerate(self.planner.stops_file.stops):
            if stop.name in status['visited']:
                color = (0.2, 0.4, 1.0)
            elif stop.name in status['skipped']:
                color = (0.9, 0.2, 0.2)
            elif stop.name in status['remaining'] or not self.tour.active:
                color = (0.1, 0.8, 0.3)
            else:
                color = (0.6, 0.6, 0.6)
            for kind, z in ((Marker.CYLINDER, 0.05), (Marker.TEXT_VIEW_FACING, 0.45)):
                m = Marker()
                m.header.frame_id = frame
                m.ns = 'stops' if kind == Marker.CYLINDER else 'labels'
                m.id = i
                m.type = kind
                m.pose.position.x, m.pose.position.y, m.pose.position.z = \
                    stop.pose.x, stop.pose.y, z
                m.pose.orientation.w = 1.0
                if kind == Marker.CYLINDER:
                    m.scale.x = m.scale.y = 0.3
                    m.scale.z = 0.1
                else:
                    m.scale.z = 0.25
                    m.text = stop.title
                m.color.r, m.color.g, m.color.b = color
                m.color.a = 0.9
                markers.markers.append(m)
        plan = self.tour.plan if self.tour.active else self.planner.plan()
        start = self.robot.pose() if self.tour.active else None
        route = Marker()
        route.header.frame_id = frame
        route.ns = 'route'
        route.type = Marker.LINE_STRIP
        route.scale.x = 0.04
        route.color.b, route.color.g, route.color.a = 1.0, 0.5, 0.8
        route.pose.orientation.w = 1.0
        if plan is not None:
            for cell in self.planner.route_cells(plan, start):
                x, y = self.planner.grid.cell_to_world(cell)
                route.points.append(Point(x=x, y=y, z=0.02))
        markers.markers.append(route)
        self._marker_pub.publish(markers)

    def stop_everything(self) -> None:
        """Cancel goals and speech on shutdown."""
        self.robot.cancel_navigation()
        self.robot.cancel_undock()
        self.robot.stop_speaking()


def main(args=None):
    """Entry point for ``ros2 run tour_guide_tb4 tour_controller``."""
    rclpy.init(args=args)
    node = TourGuideNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_everything()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
