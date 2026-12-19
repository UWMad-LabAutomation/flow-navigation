#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Decide who owns the rail and arms, and grant handoffs only from a safe, docked stop."""

import math

from action_msgs.msg import GoalStatus
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_motion import stroke_from_height
from robot_rail_interfaces.msg import RailState, RobotMode
from robot_rail_interfaces.srv import Handoff
import tf2_ros
import yaml


MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def load_docks(path):
    """Read named dock poses: x, y, yaw, tolerances and the rail range they must clear."""
    docks = yaml.safe_load(open(path))['docks']
    for name, dock in docks.items():
        for key in ('x', 'y', 'yaw'):
            if not math.isfinite(float(dock[key])):
                raise ValueError(f'Dock {name} has a non-finite {key}')
        dock.setdefault('position_tolerance', .05)
        dock.setdefault('yaw_tolerance', .05)
    return docks


def spread(variance):
    """
    Return a standard deviation, or infinity for a missing or invalid variance.

    Variances a hair below zero are rounding noise (AMCL reports about -4e-14
    right after a fixed initial pose) and count as zero.
    """
    if not math.isfinite(variance) or variance < -1e-9:
        return math.inf
    return math.sqrt(max(variance, 0.))


def dock_error(dock, pose):
    """Return position error (m) and absolute wrapped yaw error (rad) to a dock."""
    x, y, yaw = pose
    return (math.hypot(x - dock['x'], y - dock['y']),
            abs(math.remainder(yaw - dock['yaw'], 2 * math.pi)))


class ModeManager(Node):
    """Navigation owns the base, rail and arms; manipulation gets them only by handoff."""

    def __init__(self):
        """Declare parameters, track the robot's state and offer the handoff service."""
        super().__init__('mode_manager')
        for name, default in {
                'docks_file': '', 'height_file': '', 'position_at_zero': .75,
                'max_position_std': .15, 'max_yaw_std': .2, 'max_base_speed': .03,
                'max_base_yaw_rate': .05, 'state_timeout': 1.5, 'height_offset': 0.0,
                'base_frame': 'base_footprint', 'map_frame': 'map'}.items():
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value  # noqa: E731
        if not get('docks_file') or not get('height_file'):
            raise ValueError('mode_manager needs docks_file and height_file')
        self.docks = load_docks(get('docks_file'))
        self.clearance = RailClearance(get('height_file'))
        self.zero = float(get('position_at_zero'))
        self.offset = float(get('height_offset'))
        self.mode, self.dock = 'NAVIGATION', ''
        self.rail = self.base_speed = self.base_yaw = self.amcl = None
        self.rail_time = 0.
        self.nav_active = False
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(RailState, '/rail/state', self._rail, 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl, 10)
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self._nav_status, 10)
        self.publisher = self.create_publisher(RobotMode, '/robot_mode', MODE_QOS)
        self.create_service(Handoff, '/robot_mode/handoff', self._handoff)
        self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info(f'Navigation owns the robot. Docks: {sorted(self.docks)}')

    def _rail(self, msg):
        self.rail = msg
        self.rail_time = self.get_clock().now().nanoseconds * 1e-9

    def _odom(self, msg):
        t = msg.twist.twist
        self.base_speed, self.base_yaw = math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)

    def _amcl(self, msg):
        self.amcl = msg.pose.covariance

    def _nav_status(self, msg):
        self.nav_active = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                           GoalStatus.STATUS_CANCELING) for s in msg.status_list)

    def _publish(self):
        message = RobotMode(mode=self.mode, dock=self.dock)
        message.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)

    def _pose(self):
        try:
            t = self.tf.lookup_transform(self.get_parameter('map_frame').value,
                                         self.get_parameter('base_frame').value,
                                         rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def manipulation_blocker(self):
        """Return why manipulation cannot be granted now, or an empty string and the dock."""
        get = lambda n: float(self.get_parameter(n).value)  # noqa: E731
        if self.mode != 'NAVIGATION':
            return f'already in {self.mode}', ''
        if self.base_speed is None or self.base_speed > get('max_base_speed') or (
                self.base_yaw > get('max_base_yaw_rate')):
            return 'base is moving or its speed is unknown', ''
        if self.nav_active:
            return 'a navigation goal is still active', ''
        age = self.get_clock().now().nanoseconds * 1e-9 - self.rail_time
        if self.rail is None or age > get('state_timeout') or self.rail.moving:
            return 'rail is moving or its state is stale', ''
        if self.amcl is None or max(spread(self.amcl[0]), spread(self.amcl[7])) > get(
                'max_position_std') or spread(self.amcl[35]) > get('max_yaw_std'):
            return 'localization is missing or too uncertain', ''
        pose = self._pose()
        if pose is None:
            return 'no map pose', ''
        for name, dock in self.docks.items():
            error, yaw = dock_error(dock, pose)
            if error <= dock['position_tolerance'] and yaw <= dock['yaw_tolerance']:
                low, high = dock.get('rail_range', [None, None])
                low, high = (None if v is None else stroke_from_height(v, self.offset)
                             for v in (low, high))
                blocked = self.clearance.rail_sweep_blocked(*pose, low, high, self.zero)
                if blocked:
                    return f'rail travel at {name} is blocked: {blocked}', ''
                return '', name
        return 'not within tolerance of any dock', ''

    def _handoff(self, request, response):
        target = request.to.upper()
        if target == 'MANIPULATION':
            try:
                why, dock = self.manipulation_blocker()
            except Exception as error:  # refuse rather than crash the safety gate
                why, dock = f'handoff check failed: {error}', ''
                self.get_logger().error(why)
            if why:
                response.accepted, response.message = False, why
            else:
                self.mode, self.dock = 'MANIPULATION', dock
                response.accepted = True
                response.message = f'manipulation owns the robot at {dock}'
        elif target == 'NAVIGATION':
            if self.mode != 'MANIPULATION':
                response.accepted, response.message = False, f'already in {self.mode}'
            elif not request.arms_stowed:
                response.accepted, response.message = False, 'arms must be stowed first'
            elif self.rail is None or self.rail.moving:
                response.accepted, response.message = False, 'rail is moving or unknown'
            else:
                self.mode, self.dock = 'NAVIGATION', ''
                response.accepted, response.message = True, 'navigation owns the robot'
        else:
            response.accepted, response.message = False, 'to must be NAVIGATION or MANIPULATION'
        self.get_logger().info(f'Handoff to {target}: {response.accepted} ({response.message})')
        self._publish()
        return response


def main():
    """Run the mode manager."""
    rclpy.init()
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
