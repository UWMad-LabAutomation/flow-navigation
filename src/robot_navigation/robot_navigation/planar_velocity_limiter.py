# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Bound total planar speed after smoothing and before collision monitoring."""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_navigation.lateral_gate import (
    is_tight, LATERAL_CAP, LateralGate, scan_points, scene_moved, STOPPED_MOVE, STOPPED_TURN)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import tf2_ros


def limit_velocity(vx, vy, wz, max_speed, max_yaw_rate):
    """Preserve translation direction, cap speed, and reject nonfinite commands."""
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return 0.0, 0.0, 0.0
    scale = min(1.0, max_speed / math.hypot(vx, vy)) if vx or vy else 1.0
    return vx * scale, vy * scale, max(-max_yaw_rate, min(max_yaw_rate, wz))


def resume_axis(previous, requested, increase):
    """Limit acceleration after a gate opens without delaying a stop or exceeding demand."""
    if previous * requested < 0:
        return 0.0
    return math.copysign(min(abs(requested), abs(previous) + increase), requested)


class PlanarVelocityLimiter(Node):
    """Apply the physical translation limit to every smoothed Twist command."""

    def __init__(self):
        """Configure limits, output, and a stale-command stop timer."""
        super().__init__('planar_velocity_limiter')
        fixed = ParameterDescriptor(read_only=True)
        self.max_speed = self.declare_parameter('max_speed', 0.63, fixed).value
        self.max_yaw_rate = self.declare_parameter('max_yaw_rate', 0.8, fixed).value
        self.timeout = self.declare_parameter('command_timeout', 0.5, fixed).value
        if not all(math.isfinite(v) and v > 0 for v in (
                self.max_speed, self.max_yaw_rate, self.timeout)):
            raise ValueError('Velocity limits and command_timeout must be finite and positive')
        # The lab launch gates on /robot_mode so the base holds still unless
        # navigation owns the robot (during manipulation and handoffs).
        self.gated = self.declare_parameter('gate_on_mode', False, fixed).value
        self.mode = 'UNKNOWN'
        if self.gated:
            from robot_navigation.rail_navigation import MODE_QOS
            from robot_rail_interfaces.msg import RobotMode
            self.create_subscription(
                RobotMode, '/robot_mode', lambda m: setattr(self, 'mode', m.mode), MODE_QOS)
        self.gate = None
        zones = self.declare_parameter('lateral_zones', Parameter.Type.DOUBLE_ARRAY, fixed).value
        if zones is not None and len(zones):
            self._start_lateral_gate(list(zones))
        self.passing = None
        if self.declare_parameter('yield_to_people', False, fixed).value:
            from robot_navigation.pedestrian import PassingObserver
            self.passing = PassingObserver(self, self.declare_parameter('live_grid', False).value)
            if self.gate is None:
                self.resume_accel = (.6, .6)
                self.previous_xy = (0., 0.)
        self.last_command = None
        self.previous_yaw = 0.
        self.require_inputs = self.declare_parameter('require_isaac_inputs', False, fixed).value
        self.inputs_stamp = None
        if self.require_inputs:
            self.create_subscription(Bool, '/isaac_inputs/ready', self._inputs, 1)
        self.publisher = self.create_publisher(Twist, 'cmd_vel_limited', 1)
        self.subscription = self.create_subscription(
            Twist, 'cmd_vel_smoothed', self.on_command, 1)
        self.timer = self.create_timer(0.05, self.check_timeout)

    def _inputs(self, msg):
        self.inputs_stamp = self.get_clock().now() if msg.data else None

    def _inputs_stale(self, now):
        return self.require_inputs and (self.inputs_stamp is None or not
                                        0 <= (now - self.inputs_stamp).nanoseconds <= 200_000_000)

    def _start_lateral_gate(self, flat):
        """Allow sideways travel only in the given rectangles, or in a still tight space."""
        if len(flat) % 4:
            raise ValueError('lateral_zones needs x0, y0, x1, y1 for every rectangle')
        self.gate = LateralGate([tuple(flat[i:i + 4]) for i in range(0, len(flat), 4)])
        self.resume_accel = self.declare_parameter('resume_accel', [0.6, 0.6]).value
        if len(self.resume_accel) != 2 or not all(
                math.isfinite(a) and a > 0 for a in self.resume_accel):
            raise ValueError('resume_accel needs positive x and y acceleration limits')
        self.previous_xy = (0., 0.)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.odom_pose = None
        self.costmap = None
        self.costmap_cache = (None, None)
        self.previous_scan = None
        self.latest_scan_stamp = None
        self.last_motion = self.get_clock().now()
        self.last_warning = 0.0
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, 'local_costmap/costmap', lambda m: setattr(self, 'costmap', m), 1)

    @staticmethod
    def _yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _map_pose(self, now):
        try:
            pose = self.tf.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        if not -.05 <= (now - Time.from_msg(pose.header.stamp)).nanoseconds * 1e-9 < .5:
            return None
        t = pose.transform
        return t.translation.x, t.translation.y, self._yaw(t.rotation)

    def _on_odom(self, message):
        p = message.pose.pose
        self.odom_stamp = Time.from_msg(message.header.stamp)
        self.odom_pose = (p.position.x, p.position.y, self._yaw(p.orientation))

    def _on_scan(self, message):
        """Compare returns half a second apart in the odom frame to see anything move."""
        if self.odom_pose is None:
            return
        now = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now() - now).nanoseconds * 1e-9
        if not -.05 <= age < .4 or abs((now - self.odom_stamp).nanoseconds) > 300_000_000:
            self.previous_scan = None
            return
        points = scan_points(message.ranges, message.angle_min, message.angle_increment,
                             self.odom_pose)
        if not len(points):
            self.previous_scan = None
            return
        # The motion reference is held for 0.5 s. Use the latest valid observation
        # for the 0.4 s freshness check so a continuous stream never looks stale.
        self.latest_scan_stamp = now
        if self.previous_scan is not None:
            gap = (now - self.previous_scan[2]).nanoseconds * 1e-9
            if gap < 0 or gap >= 1.5:
                self.previous_scan = None
            elif gap < 0.5:
                return
        if self.previous_scan is None:
            self.last_motion = now
        else:
            # Our own motion shifts every return, so compare only while stopped and treat a
            # moving base as a scene we have not yet watched.
            before = self.previous_scan[1]
            turned = abs(math.atan2(math.sin(self.odom_pose[2] - before[2]),
                                    math.cos(self.odom_pose[2] - before[2])))
            moved = math.hypot(self.odom_pose[0] - before[0], self.odom_pose[1] - before[1])
            if moved > STOPPED_MOVE or turned > STOPPED_TURN:
                self.last_motion = now
            elif scene_moved(self.previous_scan[0], before, points, self.odom_pose):
                self.last_motion = now
        self.previous_scan = (points, self.odom_pose, now)

    def _tight(self, pose, now):
        """Return whether a lethal cell is close to the body, using the latest local costmap."""
        grid = self.costmap
        if (grid is None or pose is None or grid.header.frame_id != 'map'
                or not 0 <= (now - Time.from_msg(grid.header.stamp)).nanoseconds * 1e-9 < 1.5):
            return None
        if self.costmap_cache[0] is not grid:
            data = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
            self.costmap_cache = (grid, data)
        info = grid.info
        return is_tight(self.costmap_cache[1], info.width, info.height, info.resolution,
                        (info.origin.position.x, info.origin.position.y), pose)

    def _gate(self, vx, vy, wz):
        if abs(vy) <= self.gate.cap:
            return vx, vy, wz
        now = self.get_clock().now()
        # No recent scan means we cannot tell that the scene is still, so it is not.
        still = 0.0
        if self.previous_scan is not None:
            age = (now - self.latest_scan_stamp).nanoseconds * 1e-9
            if -.05 <= age < .4:
                still = (self.previous_scan[2] - self.last_motion).nanoseconds * 1e-9
        pose = self._map_pose(now)
        tight = self._tight(pose, now)
        if tight is None:
            tight, still = True, 0.0
        vx, vy, wz, reason = self.gate.apply(vx, vy, wz, pose, tight, still)
        seconds = now.nanoseconds * 1e-9
        if reason and seconds - self.last_warning > 5.0:
            self.last_warning = seconds
            if tight and pose is not None:
                reason += f' (scene still for {still:.1f} s of {self.gate.hold:g} s)'
            self.get_logger().warn(f'Lateral travel limited: {reason}')
        return vx, vy, wz

    def on_command(self, command):
        """Publish a capped planar command, leaving collision monitoring last."""
        result = Twist()
        speed, turn = self.max_speed, self.max_yaw_rate
        if self.passing is not None:
            speed = min(speed, self.passing.track.speed)
            if speed == 0.:
                turn = 0.
        result.linear.x, result.linear.y, result.angular.z = limit_velocity(
            command.linear.x, command.linear.y, command.angular.z,
            speed, turn)
        if self.gate is not None:
            result.linear.x, result.linear.y, result.angular.z = self._gate(
                result.linear.x, result.linear.y, result.angular.z)
        elif self.passing is not None and not self.gated:
            # Flat maps have no registered exceptions for blind strafing.
            result.linear.y = max(-LATERAL_CAP, min(LATERAL_CAP, result.linear.y))
        now = self.get_clock().now()
        if (self.gated and self.mode != 'NAVIGATION') or self._inputs_stale(now):
            result = Twist()
        if self.gate is not None or self.passing is not None:
            dt = 0. if self.last_command is None else (now - self.last_command).nanoseconds * 1e-9
            if not 0 <= dt <= self.timeout:
                self.previous_xy = (0., 0.)
                self.previous_yaw = 0.
                dt = 0.
            self.previous_xy = tuple(
                resume_axis(old, demand, accel * dt)
                for old, demand, accel in zip(
                    self.previous_xy, (result.linear.x, result.linear.y), self.resume_accel))
            result.linear.x, result.linear.y = self.previous_xy
            # Match the lab/Isaac smoother's 1 rad/s² when a stop is released.
            self.previous_yaw = result.angular.z = resume_axis(
                self.previous_yaw, result.angular.z, dt)
        self.last_command = now
        self.publisher.publish(result)

    def check_timeout(self):
        """Stop once when upstream commands go stale or simulation time resets."""
        if self.passing is not None:
            self.passing.process()
        if self.last_command is None:
            return
        age = (self.get_clock().now() - self.last_command).nanoseconds * 1e-9
        if age < 0 or age > self.timeout or self._inputs_stale(self.get_clock().now()):
            self.previous_xy = (0., 0.)
            self.previous_yaw = 0.
            self.publisher.publish(Twist())
            self.last_command = None


def main(args=None):
    """Run the planar velocity limiter."""
    rclpy.init(args=args)
    node = PlanarVelocityLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
