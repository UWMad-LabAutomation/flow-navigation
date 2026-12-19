#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Move the vertical rail slowly, only while navigation owns it and its travel is clear."""

import math
import threading

from geometry_msgs.msg import PoseStamped  # noqa: F401  (tf2 registers this type)
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_motion import height_from_stroke, RailProfile, stroke_from_height
from robot_rail_interfaces.action import MoveRail
from robot_rail_interfaces.msg import RailState, RobotMode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
import tf2_ros


MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


class RailController(Node):
    """Own the rail motion: limited speed, clear travel, stopped base, one commander."""

    def __init__(self):
        """Declare parameters and connect to the rail joint, odometry, TF and Nav2."""
        super().__init__('rail_controller')
        for name, default in {
                'joint_name': 'linear_rail', 'stroke': 1.0, 'position_at_zero': .75,
                # User limit 0.10 m/s: the elevator maximum with rails is 0.3 m/s and
                # its power draw is large. Acceleration is provisional.
                'max_speed': 0.10, 'max_accel': 0.05, 'end_margin': 0.01,
                'height_file': '', 'rate': 20.0, 'state_timeout': 1.0,
                'max_base_speed': 0.03, 'max_base_yaw_rate': 0.05,
                'max_tracking_error': 0.05, 'position_tolerance': 0.01, 'height_offset': 0.0,
                'base_frame': 'base_footprint',
                'map_frame': 'map', 'collision_monitor': 'collision_monitor',
                'monitor_sources': [''], 'monitor_min_heights': [0.0],
                'monitor_max_heights': [0.0]}.items():
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value  # noqa: E731
        self.joint = get('joint_name')
        self.stroke = float(get('stroke'))
        self.zero = float(get('position_at_zero'))
        self.margin = float(get('end_margin'))
        self.rate = float(get('rate'))
        self.max_base_speed = float(get('max_base_speed'))
        self.max_base_yaw = float(get('max_base_yaw_rate'))
        self.max_error = float(get('max_tracking_error'))
        self.timeout = float(get('state_timeout'))
        self.tolerance = float(get('position_tolerance'))
        # Goals and reports use the beam-top height above the floor; stroke stays internal.
        self.offset = float(get('height_offset'))
        if not (self.stroke > 0 and 0 <= self.zero <= self.stroke):
            raise ValueError('Invalid rail stroke or exported-pose position')
        if not get('height_file'):
            raise ValueError('rail_controller needs the lab height_file for clearance checks')
        self.clearance = RailClearance(get('height_file'))
        sources = [s for s in get('monitor_sources') if s]
        self.monitor = dict(zip(sources, zip(get('monitor_min_heights'),
                                             get('monitor_max_heights'))))
        self.monitor_client = AsyncParameterClient(self, get('collision_monitor'))
        self.monitor_futures, self.monitor_ok, self.monitor_q = [], True, None

        self.lock = threading.Lock()
        self.profile = None
        self.measured = None
        self.measured_time = 0.
        self.mode = 'NAVIGATION'
        self.base_speed = self.base_yaw = None
        self.busy = False
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(JointState, '/joint_states', self._joint, 10)
        self.create_subscription(RobotMode, '/robot_mode', self._mode, MODE_QOS)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._costmap, 1)
        self.command = self.create_publisher(Float64, '/rail/joint_command', 10)
        self.state = self.create_publisher(RailState, '/rail/state', 10)
        self.moving = False
        self.target = math.nan
        self.create_timer(1. / self.rate, self._tick)
        self.server = ActionServer(
            self, MoveRail, '/rail/move', self._execute, goal_callback=self._goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            f'Rail ready: stroke {self.stroke} m, max {get("max_speed")} m/s, '
            f'{len(self.monitor)} collision-monitor sources follow the lift')

    def _now(self):
        """Return ROS time in seconds, which follows the simulation clock."""
        return self.get_clock().now().nanoseconds * 1e-9

    # --- inputs -----------------------------------------------------------
    def _joint(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == self.joint and math.isfinite(position):
                with self.lock:
                    self.measured = position + self.zero
                    self.measured_time = self._now()
                    if self.profile is None:
                        self.profile = RailProfile(
                            self.measured, float(self.get_parameter('max_speed').value),
                            float(self.get_parameter('max_accel').value))

    def _mode(self, msg):
        self.mode = msg.mode

    def _odom(self, msg):
        twist = msg.twist.twist
        self.base_speed = math.hypot(twist.linear.x, twist.linear.y)
        self.base_yaw = abs(twist.angular.z)

    def _costmap(self, msg):
        # Only lethal cells (100) over free map count; 99 and below is inflation.
        if (msg.info.width, msg.info.height) != (self.clearance.width, self.clearance.height):
            return
        grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        self.clearance.set_live(grid >= 100)

    # --- helpers ------------------------------------------------------------
    def _pose(self):
        try:
            t = self.tf.lookup_transform(
                self.get_parameter('map_frame').value, self.get_parameter('base_frame').value,
                rclpy.time.Time())
        except tf2_ros.TransformException as error:
            return None, f'no map pose: {error}'
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw), ''

    def _fresh(self):
        return self.measured is not None and self._now() - self.measured_time < self.timeout

    def _travel_blocked(self, p0, p1):
        pose, why = self._pose()
        if pose is None:
            return why
        return self.clearance.rail_sweep_blocked(*pose, p0, p1, self.zero)

    def _base_still(self):
        return (self.base_speed is not None and self.base_speed <= self.max_base_speed
                and self.base_yaw <= self.max_base_yaw)

    def _sync_monitor(self, position, force=False):
        """Move the arm/rail height bands of the collision monitor with the lift."""
        if not self.monitor:
            return True
        failed = [f for f in self.monitor_futures if f.done() and not all(
            r.successful for r in f.result().results)]
        self.monitor_futures = [f for f in self.monitor_futures if not f.done()]
        if failed:
            self.monitor_ok = False
            self.get_logger().error('Collision monitor rejected a rail height update')
        q = position - self.zero
        if not force and self.monitor_q is not None and abs(q - self.monitor_q) < .01:
            return self.monitor_ok
        if not self.monitor_client.services_are_ready():
            return False
        values = []
        for source, (low, high) in self.monitor.items():
            values += [Parameter(f'{source}.min_height', Parameter.Type.DOUBLE, low + q),
                       Parameter(f'{source}.max_height', Parameter.Type.DOUBLE, high + q)]
        self.monitor_futures.append(self.monitor_client.set_parameters(values))
        self.monitor_q = q
        return self.monitor_ok

    def _publish(self, setpoint=None):
        with self.lock:
            profile, measured = self.profile, self.measured
        if profile is None:
            return
        message = RailState()
        message.header.stamp = self.get_clock().now().to_msg()
        stroke = measured if measured is not None else profile.position
        message.position_m = height_from_stroke(stroke, self.offset)
        message.velocity_mps = profile.velocity
        message.target_m = (height_from_stroke(self.target, self.offset)
                            if self.moving else math.nan)
        message.moving = self.moving
        message.owner = self.mode
        self.state.publish(message)
        hold = Float64()
        hold.data = (profile.position if setpoint is None else setpoint) - self.zero
        self.command.publish(hold)

    def _tick(self):
        if not self.moving:
            if self.measured is not None:
                self._sync_monitor(self.measured)
            self._publish()

    # --- action -----------------------------------------------------------
    def _goal(self, goal):
        target = stroke_from_height(goal.position_m, self.offset)
        speed = goal.speed_scale if goal.speed_scale != 0 else 1.0
        if not (math.isfinite(target) and self.margin <= target <= self.stroke - self.margin
                and math.isfinite(speed) and 0 < speed <= 1):
            self.get_logger().warning('Rejected rail goal with an invalid position or speed')
            return GoalResponse.REJECT
        return GoalResponse.REJECT if self.busy else GoalResponse.ACCEPT

    def _finish(self, handle, ok, message):
        self.moving = False
        self.busy = False
        with self.lock:
            final = (height_from_stroke(self.measured, self.offset)
                     if self.measured is not None else math.nan)
        self._publish()  # report idle before the caller learns the move ended
        (handle.succeed if ok else handle.abort)()
        self.get_logger().info(f'Rail move {"done" if ok else "stopped"}: {message}')
        return MoveRail.Result(success=ok, message=message, final_position_m=final)

    def _execute(self, handle):
        self.busy = True
        goal = handle.request
        target = stroke_from_height(goal.position_m, self.offset)
        scale = goal.speed_scale if goal.speed_scale != 0 else 1.0
        if self.mode != 'NAVIGATION':
            return self._finish(handle, False, f'rail is owned by {self.mode}')
        if not self._fresh() or self.profile is None:
            return self._finish(handle, False, 'no current rail joint state')
        if not self._base_still():
            return self._finish(handle, False, 'base is moving or its speed is unknown')
        if not self._sync_monitor(self.measured, force=True) and self.monitor:
            return self._finish(handle, False, 'collision monitor heights not available')
        blocked = self._travel_blocked(self.measured, target)
        if blocked:
            return self._finish(handle, False, f'rail travel blocked: {blocked}')
        with self.lock:
            self.profile.position = self.measured
            self.profile.velocity = 0.
            self.profile.go(target, scale)
        self.target, self.moving = target, True
        nominal = 1. / self.rate
        started = last = self._now()
        limit = abs(target - self.measured) / (self.profile.limit) * 2 + 10
        feedback = MoveRail.Feedback()
        while rclpy.ok():
            # Step by elapsed ROS time so a slower-than-real-time simulation
            # cannot let the setpoint outrun the rail.
            now = self._now()
            dt, last = min(max(now - last, 0.), 4 * nominal), now
            if handle.is_cancel_requested:
                self.profile.stop()
            reason = ''
            if self.mode != 'NAVIGATION':
                reason = f'ownership moved to {self.mode}'
            elif not self._fresh():
                reason = 'rail joint state lost'
            elif not self._base_still():
                reason = 'base started moving'
            elif abs(self.profile.position - self.measured) > self.max_error:
                reason = 'rail is not following its setpoint'
            elif not self._sync_monitor(self.measured):
                reason = 'collision monitor heights not updating'
            elif now - started > limit:
                reason = 'timed out'
            else:
                reason = self._travel_blocked(self.measured, self.profile.target) or ''
                reason = f'travel blocked: {reason}' if reason else ''
            if reason and not self.profile.done:
                self.profile.stop()
            setpoint = self.profile.step(dt)
            self._publish(setpoint)
            feedback.position_m = height_from_stroke(self.measured, self.offset)
            feedback.velocity_mps = self.profile.velocity
            handle.publish_feedback(feedback)
            if reason and abs(self.profile.velocity) < 1e-6:
                self.profile.target = self.profile.position
                return self._finish(handle, False, reason)
            if handle.is_cancel_requested and abs(self.profile.velocity) < 1e-6:
                return self._finish(handle, False, 'cancelled')
            if self.profile.done and abs(self.measured - target) < self.tolerance:
                height = height_from_stroke(self.measured, self.offset)
                return self._finish(handle, True, f'beam top at {height:.3f} m')
            self.get_clock().sleep_for(Duration(seconds=nominal))
        return self._finish(handle, False, 'shutdown')


def main():
    """Run the rail controller."""
    rclpy.init()
    node = RailController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
