#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Drive to a dock, confirm the rail can travel there, set its height and optionally hand off."""

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.time import Time
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_motion import stroke_from_height
from robot_navigation.rail_navigation import (
    dock_aligned, dock_sweep_blocked, load_docks, make_side_node, map_pose, MODE_QOS,
    spin_with_side_node)
from robot_rail_interfaces.action import DockAndPrepare, MoveRail
from robot_rail_interfaces.msg import RailState, RobotMode
from robot_rail_interfaces.srv import Handoff
import tf2_ros


class DockManager(Node):
    """Run: check dock, navigate, align, re-check, move the rail, hand off."""

    def __init__(self):
        """Declare parameters and create the Nav2, rail and handoff clients."""
        super().__init__('dock_manager')
        for name, default in {
                'docks_file': '', 'height_file': '', 'position_at_zero': .75, 'stroke': 1.0,
                'height_offset': 0.0, 'transit_height_m': 0.0, 'align_attempts': 2,
                'settle_time': 1.0, 'rail_speed_scale': 1.0,
                'base_frame': 'base_footprint', 'map_frame': 'map'}.items():
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value  # noqa: E731
        self.docks = load_docks(get('docks_file'))
        self.clearance = RailClearance(get('height_file'))
        self.zero = float(get('position_at_zero'))
        self.stroke = float(get('stroke'))
        self.offset = float(get('height_offset'))
        # Blocking action code runs on a wall-time side node; see make_side_node.
        self.side = make_side_node('dock_manager_actions')
        group = ReentrantCallbackGroup()
        self.mode = 'UNKNOWN'
        self.rail_state = None
        self.create_subscription(RailState, '/rail/state', lambda m: setattr(
            self, 'rail_state', m), 10)
        self.create_subscription(RobotMode, '/robot_mode', lambda m: setattr(
            self, 'mode', m.mode), MODE_QOS)
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.nav = ActionClient(
            self.side, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self.rail = ActionClient(self.side, MoveRail, '/rail/move', callback_group=group)
        self.handoff = self.side.create_client(
            Handoff, '/robot_mode/handoff', callback_group=group)
        self.server = ActionServer(
            self.side, DockAndPrepare, '/dock_and_prepare', self._execute,
            goal_callback=self._goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        self.goal_lock = threading.Lock()
        self.get_logger().info(f'Dock and prepare ready. Docks: {sorted(self.docks)}')

    def _goal(self, goal):
        if goal.dock not in self.docks:
            return GoalResponse.REJECT
        dock = self.docks[goal.dock]
        heights = [goal.rail_position_m if not math.isnan(goal.rail_position_m)
                   else dock.get('rail_height_m'), self._transit(dock)]
        valid = all(h is None or (math.isfinite(h) and 0 < stroke_from_height(
            h, self.offset) < self.stroke) for h in heights)
        if not valid or not self.goal_lock.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _transit(self, dock):
        """Beam-top height (m) to travel at: the dock's own value, else the launch default."""
        height = dock.get('transit_height_m', self.get_parameter('transit_height_m').value)
        return None if not height else float(height)

    def _travel_ready(self, height):
        state = self.rail_state
        if state is None or state.moving or not math.isfinite(state.position_m):
            return False
        age = (self.get_clock().now() - Time.from_msg(state.header.stamp)).nanoseconds
        return (-50_000_000 <= age < 500_000_000
                and (height is None or abs(state.position_m-height) <= .01))

    def _send(self, handle, client, goal):
        if handle.is_cancel_requested or self.mode != 'NAVIGATION':
            return None
        sent = client.send_goal_async(goal)
        if not self._wait(sent, handle, 10):
            # A cancellation can arrive before Nav2 or the rail acknowledges.
            # Do not leave a late acceptance driving without a parent action.
            def cancel_late(future):
                if not future.exception() and future.result().accepted:
                    future.result().cancel_goal_async()
            sent.add_done_callback(cancel_late)
            return None
        return sent.result() if sent.result().accepted else None

    def _move_rail(self, handle, height):
        """Run a rail move to a beam-top height. Return an error message, or '' on success."""
        move = MoveRail.Goal(position_m=height,
                             speed_scale=float(self.get_parameter('rail_speed_scale').value))
        sent = self._send(handle, self.rail, move)
        if sent is None:
            return 'rail controller rejected the move'
        result = sent.get_result_async()
        if not self._wait(result, handle, 180) or not result.result().result.success:
            sent.cancel_goal_async()
            return 'rail move failed: ' + (
                result.result().result.message if result.done() else 'timed out')
        return ''

    def _wait(self, future, handle, timeout):
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if handle.is_cancel_requested or time.monotonic() - start > timeout:
                return False
            time.sleep(.05)
        return future.done()

    def _fail(self, handle, message):
        self.get_logger().warning(f'Dock failed: {message}')
        (handle.canceled if handle.is_cancel_requested else handle.abort)()
        return DockAndPrepare.Result(success=False, message=message)

    def _stage(self, handle, text):
        handle.publish_feedback(DockAndPrepare.Feedback(stage=text))
        self.get_logger().info(text)

    def _go(self, handle, dock):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.get_parameter('map_frame').value
        goal.pose.pose.position.x, goal.pose.pose.position.y = dock['x'], dock['y']
        goal.pose.pose.orientation.z = math.sin(dock['yaw'] / 2)
        goal.pose.pose.orientation.w = math.cos(dock['yaw'] / 2)
        sent = self._send(handle, self.nav, goal)
        if sent is None:
            return 'Nav2 did not accept the dock goal'
        result = sent.get_result_async()
        transit = self._transit(dock)
        while rclpy.ok() and not result.done():
            if (handle.is_cancel_requested or self.mode != 'NAVIGATION'
                    or not self._travel_ready(transit)):
                sent.cancel_goal_async()
                return 'cancelled or lost navigation ownership or transit height'
            time.sleep(.1)
        return '' if result.result().status == 4 else 'Nav2 did not reach the dock'

    def _execute(self, handle):
        try:
            return self._run_goal(handle)
        finally:
            self.goal_lock.release()

    def _run_goal(self, handle):
        request = handle.request
        dock = self.docks[request.dock]
        if self.mode != 'NAVIGATION':
            return self._fail(handle, f'robot is in {self.mode} mode')
        if not (self.nav.wait_for_server(5) and self.rail.wait_for_server(5)):
            return self._fail(handle, 'Nav2 or the rail controller is not running')
        # Reject a dock whose rail travel is blocked before driving anywhere.
        target = (dock['x'], dock['y'], dock['yaw'])
        blocked = dock_sweep_blocked(self, dock, target, planned=True)
        if blocked:
            return self._fail(handle, f'rail travel at {request.dock} is blocked: {blocked}')
        # Carry the arms high while driving; only drop into place at the dock.
        transit = self._transit(dock)
        if not self._travel_ready(None):
            return self._fail(handle, 'rail is moving or its state is stale')
        if transit is not None and not self._travel_ready(transit):
            self._stage(handle, f'raising rail to transit height {transit:.3f} m')
            why = self._move_rail(handle, transit)
            if why:
                return self._fail(handle, f'could not reach transit height: {why}')
            # The action result and the independent state topic can arrive out of order.
            deadline = time.monotonic() + 2.
            while not self._travel_ready(transit):
                if handle.is_cancel_requested or time.monotonic() > deadline:
                    return self._fail(handle, 'transit height was not confirmed')
                time.sleep(.05)
        for attempt in range(int(self.get_parameter('align_attempts').value) + 1):
            self._stage(handle, f'navigating to {request.dock} (attempt {attempt + 1})')
            why = self._go(handle, dock)
            if why:
                return self._fail(handle, why)
            time.sleep(float(self.get_parameter('settle_time').value))
            if handle.is_cancel_requested or self.mode != 'NAVIGATION':
                return self._fail(handle, 'docking interrupted before alignment')
            pose, _ = map_pose(self)
            if pose is not None and dock_aligned(dock, pose):
                break
        else:
            return self._fail(handle, f'not aligned with {request.dock} within tolerance')
        self._stage(handle, 'checking vertical travel at the actual pose')
        blocked = dock_sweep_blocked(self, dock, pose)
        if blocked:
            return self._fail(handle, f'rail travel blocked at the stop pose: {blocked}')
        final = request.rail_position_m
        if math.isnan(final):
            final = dock.get('rail_height_m', math.nan)
        if not math.isnan(final):
            self._stage(handle, f'lowering rail to {final:.3f} m')
            why = self._move_rail(handle, float(final))
            if why:
                return self._fail(handle, why)
        pose, reason = map_pose(self)
        if pose is None:
            return self._fail(handle, reason)
        if not dock_aligned(dock, pose) or dock_sweep_blocked(self, dock, pose):
            return self._fail(handle, 'lost alignment or rail clearance at the dock')
        if handle.is_cancel_requested or self.mode != 'NAVIGATION':
            return self._fail(handle, 'docking interrupted before handoff')
        if request.hand_off_to_manipulation:
            self._stage(handle, 'handing off to manipulation')
            if not self.handoff.wait_for_service(5):
                return self._fail(handle, 'handoff service is not available')
            # The rail's idle state and the base's stop may take a moment to be reported.
            for _ in range(6):
                future = self.handoff.call_async(Handoff.Request(to='MANIPULATION'))
                if not self._wait(future, handle, 10) or future.result().accepted:
                    break
                time.sleep(.5)
            if not future.done() or not future.result().accepted:
                return self._fail(handle, 'handoff refused: ' + (
                    future.result().message if future.done() else 'timed out'))
        handle.succeed()
        return DockAndPrepare.Result(success=True, message=f'ready at {request.dock}')


def main():
    """Run the dock manager."""
    rclpy.init()
    spin_with_side_node(DockManager(), threads=6)


if __name__ == '__main__':
    main()
