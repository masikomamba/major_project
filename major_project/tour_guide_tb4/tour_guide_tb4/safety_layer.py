r"""ROS 2 node for the safety layer: Project 1's behaviors between Nav2 and the wheels.

The smoothed Nav2 command goes through LiDAR steering, then the Nav2 collision
monitor. The final arbiter receives only the monitored navigation command on
``nav_cmd_vel``, along with bumper, odometry and keyboard input.

When nothing wants control (Nav2 is quiet and no key is held) the node
sends one stop command and then stays silent, so it never fights the
Create 3's own dock and undock actions.

Keyboard override, in a second terminal::

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
        -p stamped:=true -r cmd_vel:=keyboard/cmd_vel
"""

import math
import time
from typing import Optional

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from reactive_tb4.behaviors import MotionCommand, STOP
from reactive_tb4.geometry_utils import yaw_from_quaternion
from reactive_tb4.perception import FrontObstacleReport
from tour_guide_tb4.obstacle_avoidance import ObstacleAvoidance, project_front
from tour_guide_tb4.safety import (
    build_safety_arbiter, contact_sensor_blocker, needs_bumper_backup, ReverseCommandTrace,
    SafetySnapshot)


class SafetyLayer(Node):
    """Priority arbiter over Nav2, the bumper and the keyboard."""

    def __init__(self):
        """Declare parameters and set up publishers and subscriptions."""
        super().__init__('safety_layer')
        defaults = {
            'rate': 20.0,                  # Hz
            'nav_topic': 'nav_cmd_vel',    # Nav2's output (collision_monitor cmd_vel_out_topic)
            'nav_cmd_stamped': True,       # Nav2 enable_stamped_cmd_vel
            'cmd_vel_stamped': True,       # Create 3 on Jazzy takes TwistStamped
            'keyboard_topic': 'keyboard/cmd_vel',
            'keyboard_stamped': True,
            'nav_timeout': 0.5,            # s before Nav2's last command counts as stale
            'teleop_timeout': 0.75,        # s a key press keeps control (same as P1)
            'scan_timeout': 1.0,
            'escape_enabled': True,       # also honors existing opt-out configurations
            'avoid_distance': 0.30,
            'avoid_release_distance': 0.38,
            'avoid_turn_speed': 0.60,
            'detour_distance': 0.85,       # forward travel along the chosen bearing
            'gap_margin': 0.03,            # extra space on each side of the footprint
            'front_half_angle_deg': 60.0,
            'robot_radius': 0.175,
            'backup_distance': 0.15,
            'backup_speed': 0.10,
            'base_bump_reflex': True,
            'base_frame': 'base_link',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = self._param
        self._detour_distance = p('detour_distance')
        self._gap_margin = p('gap_margin')
        if not (math.isfinite(self._detour_distance)
                and self._detour_distance > p('avoid_release_distance') + p('robot_radius')
                and math.isfinite(self._gap_margin) and self._gap_margin >= 0):
            raise ValueError('Detour distance must extend beyond the release zone; '
                             'gap margin must be finite and nonnegative.')
        self._avoidance = ObstacleAvoidance(
            p('robot_radius'), p('avoid_distance'), p('avoid_release_distance'),
            p('avoid_turn_speed'))
        self._arbiter = build_safety_arbiter(
            backup_distance=p('backup_distance'), backup_speed=p('backup_speed'),
            base_bump_reflex=p('base_bump_reflex'))

        self._nav: Optional[MotionCommand] = None
        self._nav_time: Optional[Time] = None
        self._teleop: Optional[MotionCommand] = None
        self._teleop_time: Optional[Time] = None
        self._front_scan = None
        self._steering = 'nav'
        self._steering_scan = None
        self._scan_time: Optional[Time] = None
        self._bumped = False
        self._bump_started = None
        self._upstream_reverse = None
        self._hazard_time: Optional[Time] = None
        self._odom_time: Optional[Time] = None
        self._reversing_in_odom = False
        self._other_hazards = set()
        self._last_hold_reason = None
        self._reverse_start_xy = None
        self._reverse_trace = ReverseCommandTrace()
        self._backup_limited = False
        self._bump_count = 0
        self._yaw = 0.0
        self._last_xy = None
        self._forward = 0.0
        self._odometer = 0.0
        self._last_name = 'none'
        self._empty_front = FrontObstacleReport(math.inf, math.inf, p('avoid_distance'), 0.0)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        out_type = TwistStamped if p('cmd_vel_stamped') else Twist
        self._cmd_pub = self.create_publisher(out_type, 'cmd_vel', 10)
        self._behavior_pub = self.create_publisher(String, 'safety/active_behavior', 10)
        self._bumper_pub = self.create_publisher(TimeMsg, 'safety/held_bumper', 1)
        nav_type = TwistStamped if p('nav_cmd_stamped') else Twist
        self._steered_pub = self.create_publisher(nav_type, 'tour_cmd_vel', 1)
        self._via_pub = self.create_publisher(PointStamped, 'safety/detour_point', 1)
        self.create_subscription(nav_type, 'cmd_vel_smoothed', self._on_smoothed, 1)
        key_type = TwistStamped if p('keyboard_stamped') else Twist
        self.create_subscription(nav_type, p('nav_topic'), self._on_nav, 10)
        self.create_subscription(key_type, p('keyboard_topic'), self._on_keyboard, 10)
        self.create_subscription(HazardDetectionVector, 'hazard_detection', self._on_hazards,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / p('rate'), self._step)
        self.get_logger().info(f'Safety layer: {p("nav_topic")} -> cmd_vel')

    def _param(self, name: str):
        return self.get_parameter(name).value

    @staticmethod
    def _twist(msg):
        twist = msg.twist if isinstance(msg, TwistStamped) else msg
        return MotionCommand(twist.linear.x, twist.angular.z)

    def _age(self, stamp: Optional[Time]) -> float:
        if stamp is None:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    # ------------------------------------------------------------ callbacks
    def _on_nav(self, msg) -> None:
        self._nav = self._twist(msg)
        self._reverse_trace.observe('nav_cmd_vel', self._nav.linear, time.monotonic())
        self._nav_time = self.get_clock().now()

    def _on_keyboard(self, msg) -> None:
        self._teleop = self._twist(msg)
        self._teleop_time = self.get_clock().now()

    def _on_hazards(self, msg: HazardDetectionVector) -> None:
        self._hazard_time = self.get_clock().now()
        bumped = any(d.type == HazardDetection.BUMP for d in msg.detections)
        self._other_hazards = {d.type for d in msg.detections if d.type != HazardDetection.BUMP}
        limited = any(d.type == HazardDetection.BACKUP_LIMIT for d in msg.detections)
        if limited and not self._backup_limited:
            self.get_logger().warn('Create 3 reports BACKUP_LIMIT. Reverse travel is limited.')
        self._backup_limited = limited
        if bumped != self._bumped:
            if self._bumped and self._param('base_bump_reflex'):
                held = self._age(self._bump_started)
                self.get_logger().info(f'Bumper released after {held:.2f} s.')
            self._nav_time = None  # require a new monitored command after contact changes
            self._bump_started = self._hazard_time if bumped else None
            self._upstream_reverse = None
        if bumped and not self._bumped:
            self._bump_count += 1
            self.get_logger().warn('Bumper contact detected.')
        self._bumped = bumped

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_time = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
        try:
            tf = self._tf_buffer.lookup_transform(self._param('base_frame'),
                                                  msg.header.frame_id, self._scan_time)
        except TransformException:
            self._front_scan = None
            return
        self._front_scan = project_front(
            msg, tf.transform, self._avoidance.radius,
            math.radians(self._param('front_half_angle_deg')),
            self._avoidance.trigger, self._avoidance.release,
            self._detour_distance, self._gap_margin)

    def _on_smoothed(self, msg) -> None:
        nav = self._twist(msg)
        if self._bumped or not self._param('escape_enabled'):
            self._avoidance.reset()
            mode, command = 'nav', nav
        else:
            fresh = 0 <= self._age(self._scan_time) < self._param('scan_timeout')
            mode, command = self._avoidance.select(
                nav, self._front_scan if fresh else None, time.monotonic())
        if command != nav:
            twist = Twist()
            twist.linear.x, twist.angular.z = command.linear, command.angular
            if isinstance(msg, TwistStamped):
                msg.twist = twist
            else:
                msg = twist
        self._steered_pub.publish(msg)
        self._reverse_trace.observe('tour_cmd_vel', command.linear, time.monotonic())
        if self._bumped and command.linear < 0 and command.angular == 0:
            self._upstream_reverse = self.get_clock().now()
        if self._avoidance.heading is not None and self._steering_scan != self._scan_time:
            point = PointStamped()
            point.header.frame_id = self._param('base_frame')
            point.header.stamp = self._scan_time.to_msg()
            travel = self._detour_distance
            point.point.x = travel * math.cos(self._avoidance.heading)
            point.point.y = travel * math.sin(self._avoidance.heading)
            self._via_pub.publish(point)
            self._steering_scan = self._scan_time
        status = f'{mode} ({self._avoidance.block_reason})' if mode == 'blocked' else mode
        if status != self._steering:
            self.get_logger().info(f'LiDAR steering: {status}')
            self._steering = status

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_time = self.get_clock().now()
        self._reversing_in_odom = msg.twist.twist.linear.x < -0.01
        q = msg.pose.pose.orientation
        self._yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self._last_xy is not None:
            dx, dy = x - self._last_xy[0], y - self._last_xy[1]
            self._odometer += math.hypot(dx, dy)
            forward = dx * math.cos(self._yaw) + dy * math.sin(self._yaw)
            if forward > 0.0:
                self._forward += forward
        self._last_xy = (x, y)

    # ------------------------------------------------------------ main loop
    def _step(self) -> None:
        nav = self._nav if self._age(self._nav_time) < self._param('nav_timeout') else None
        teleop = self._teleop if self._age(self._teleop_time) < \
            self._param('teleop_timeout') else None
        sensor_blocker = contact_sensor_blocker(
            self._other_hazards, self._age(self._hazard_time), self._age(self._odom_time)
        ) if self._bumped else None
        snapshot = SafetySnapshot(
            bumper_pressed=self._bumped, teleop_command=teleop,
            front=self._front_scan.front if self._front_scan is not None else self._empty_front,
            yaw=self._yaw, forward_odometer=self._forward, nav_command=nav,
            bump_count=self._bump_count, odometer=self._odometer, now=time.monotonic(),
            contact_reverse_allowed=self._bumped and sensor_blocker is None)
        name, command = self._arbiter.arbitrate(snapshot)
        upstream_reverse_fresh = 0 <= self._age(self._upstream_reverse) < self._param('nav_timeout')
        if self._param('base_bump_reflex'):
            # A timestamp identifies one continuous press. A zero withdraws permission.
            eligible = self._bumped and needs_bumper_backup(
                self._age(self._bump_started), name, sensor_blocker, teleop,
                upstream_reverse_fresh or self._reversing_in_odom)
            self._bumper_pub.publish(self._bump_started.to_msg() if eligible else TimeMsg())
        if name == 'none':
            if self._last_name != 'none':
                self._publish(STOP)  # one stop, then stay quiet
        else:
            self._publish(command)
        if name in ('nav', 'backup') and command.linear < 0:
            self._reverse_trace.observe('cmd_vel', command.linear, time.monotonic())
            if self._reverse_start_xy is None and self._last_xy is not None:
                self._reverse_start_xy = self._last_xy
                self.get_logger().info(f'Passing reverse to cmd_vel: {command.linear:.6f} m/s')
        elif self._reverse_start_xy is not None:
            distance = math.dist(self._reverse_start_xy, self._last_xy)
            self.get_logger().info(f'Reverse output ended. Odometry displacement: {distance:.6f} m')
            self._reverse_start_xy = None
        summary = self._reverse_trace.summary_if_quiet(time.monotonic())
        if summary:
            self.get_logger().info(summary)
        reason = None
        if name == self._last_name == 'halt' and self._param('base_bump_reflex'):
            if sensor_blocker:
                reason = sensor_blocker
            elif teleop is not None:
                reason = 'Keyboard command is active.'
            elif nav is None or nav.linear >= 0 or nav.angular != 0:
                if upstream_reverse_fresh:
                    reason = 'Reverse requested on tour_cmd_vel; waiting for reverse on nav_cmd_vel.'
                elif self._reversing_in_odom:
                    reason = 'Odometry reports that the base is already reversing.'
                elif self._upstream_reverse is not None:
                    reason = 'The upstream reverse request expired during this bumper contact.'
                else:
                    reason = 'No straight reverse requested upstream yet.'
            else:
                reason = 'Contact reverse speed, distance or time limit reached.'
        if reason and reason != self._last_hold_reason:
            self.get_logger().warn(f'Bumper hold: {reason}')
        self._last_hold_reason = reason
        if name != self._last_name:
            self.get_logger().info(f'Safety layer: {name}')
            self._last_name = name
        self._behavior_pub.publish(String(data=name))

    def _publish(self, command: MotionCommand) -> None:
        if self._param('cmd_vel_stamped'):
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._param('base_frame')
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x = float(command.linear)
        twist.angular.z = float(command.angular)
        self._cmd_pub.publish(msg)


def main(args=None):
    """Entry point for ``ros2 run tour_guide_tb4 safety_layer``."""
    rclpy.init(args=args)
    node = SafetyLayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._publish(STOP)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
