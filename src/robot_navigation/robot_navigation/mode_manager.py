#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Decide who owns the rail and arms, and grant handoffs only from a safe, docked stop."""

import math

from action_msgs.msg import GoalStatus
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_navigation import (
    dock_aligned, dock_sweep_blocked, load_docks, map_pose, MODE_QOS)
from robot_rail_interfaces.msg import RailState, RobotMode
from robot_rail_interfaces.srv import Handoff
import tf2_ros


def spread(variance):
    """
    Return a standard deviation, or infinity for a missing or invalid variance.

    Variances a hair below zero are rounding noise (AMCL reports about -4e-14
    right after a fixed initial pose) and count as zero.
    """
    if not math.isfinite(variance) or variance < -1e-9:
        return math.inf
    return math.sqrt(max(variance, 0.))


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
        self.rail = self.base_speed = self.base_yaw = self.covariance = None
        self.rail_time = self.odom_time = self.costmap_time = None
        self.active_actions = set()
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(RailState, '/rail/state', self._rail, 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._costmap, 1)
        self.external = self.declare_parameter('external', False).value
        topic = '/localization_pose' if self.external else '/amcl_pose'
        self.create_subscription(PoseWithCovarianceStamped, topic, self._localization, 10)
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
                       'follow_path', 'spin', 'backup', 'drive_on_heading', 'assisted_teleop'):
            self.create_subscription(
                GoalStatusArray, f'/{action}/_action/status',
                lambda msg, name=action: self._nav_status(name, msg), MODE_QOS)
        self.publisher = self.create_publisher(RobotMode, '/robot_mode', MODE_QOS)
        self.create_service(Handoff, '/robot_mode/handoff', self._handoff)
        self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info(f'Navigation owns the robot. Docks: {sorted(self.docks)}')

    def _rail(self, msg):
        self.rail = msg
        self.rail_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _costmap(self, msg):
        self.costmap_time = self.clearance.update_costmap(
            msg, self.get_parameter('map_frame').value)

    def _odom(self, msg):
        self.odom_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = msg.twist.twist
        self.base_speed, self.base_yaw = math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)

    def _localization(self, msg):
        if msg.header.frame_id != self.get_parameter('map_frame').value:
            self.covariance = None
            return
        self.pose_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.covariance = msg.pose.covariance

    def _nav_status(self, name, msg):
        if any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                            GoalStatus.STATUS_CANCELING) for s in msg.status_list):
            self.active_actions.add(name)
        else:
            self.active_actions.discard(name)

    def _rail_idle(self, now):
        return (self.rail is not None and not self.rail.moving
                and math.isfinite(self.rail.position_m)
                and -.05 <= now - self.rail_time < self.get_parameter('state_timeout').value)

    def _publish(self):
        message = RobotMode(mode=self.mode, dock=self.dock)
        message.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)

    def manipulation_blocker(self):
        """Return why manipulation cannot be granted now, or an empty string and the dock."""
        get = lambda n: float(self.get_parameter(n).value)  # noqa: E731
        if self.mode != 'NAVIGATION':
            return f'already in {self.mode}', ''
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self.odom_time is None or not -.05 <= now - self.odom_time < .5
                or not self.base_speed <= get('max_base_speed')
                or not self.base_yaw <= get('max_base_yaw_rate')):
            return 'base is moving or its speed is unknown', ''
        if self.active_actions:
            return 'a navigation goal is still active', ''
        if not self._rail_idle(now):
            return 'rail is moving or its state is stale', ''
        if self.costmap_time is None or not 0 <= now - self.costmap_time < 1.:
            return 'no current local costmap for rail clearance', ''
        if self.external and (self.covariance is None or not
                              0 <= now - self.pose_stamp < get('state_timeout')):
            return 'no current external localization covariance', ''
        cov = self.covariance
        if cov is None or max(spread(cov[0]), spread(cov[7])) > get(
                'max_position_std') or spread(cov[35]) > get('max_yaw_std'):
            return 'localization is missing or too uncertain', ''
        pose, _ = map_pose(self)
        if pose is None:
            return 'no map pose', ''
        for name, dock in self.docks.items():
            if not dock_aligned(dock, pose):
                continue
            blocked = dock_sweep_blocked(self, dock, pose)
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
            elif self.active_actions:
                response.accepted, response.message = False, 'a navigation goal is still active'
            elif not self._rail_idle(self.get_clock().now().nanoseconds * 1e-9):
                response.accepted, response.message = False, 'rail is moving or its state is stale'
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
