# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Simulation bridge from the final ROS command to one isolated i2rt client."""

import os
from pathlib import Path
import socket
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_bringup.protocol import decode, encode
from robot_bringup.rail_adapter import RailAdapter, to_i2rt
from robot_bringup.watchdog import command_fault, LinkSilence, StaleCommand
from robot_rail_interfaces.msg import RailState
from std_msgs.msg import Float64, String

STOP = (0., 0., 0.)


class Bridge(Node):
    """Send at 50 Hz wall time, expire ROS commands on ROS time and latch link faults."""

    def __init__(self):
        """Open a private socketpair and start the client's venv without ROS imports."""
        super().__init__('flow_base_bridge')
        python = self.declare_parameter('client_python', '').value
        enabled = self.declare_parameter('rail_enabled', False).value
        offset = self.declare_parameter('offset', 0.).value
        stroke = self.declare_parameter('stroke', 1.).value
        self.rail = RailAdapter(offset, stroke, gain=10., tolerance=.001) if enabled else None
        self.feedback = None
        self.pending = False
        self.target = None
        self.authorized = False
        self.request = StaleCommand()
        self.permission = StaleCommand()
        if enabled:
            self.create_subscription(Float64, '/rail/joint_command', self._target, 1)
            self.create_subscription(RailState, '/rail/state', self._state, 1)
        self.cmd = STOP
        self.stale = StaleCommand()
        self.link = LinkSilence(.5, latch=True)
        self.fault = ''
        fault_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.diag = self.create_publisher(String, '/flow_base/fault', fault_qos)
        self.odom = self.create_publisher(Odometry, '/wheel/odometry/raw', 5)
        self.create_subscription(Twist, '/cmd_vel', self._command, 1)
        self.sock, other = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sock.setblocking(False)
        env = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1]),
                   PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1')
        with other:
            self.process = subprocess.Popen(
                [python, '-m', 'robot_bringup.i2rt_link', str(other.fileno()),
                 'rail' if enabled else 'base'], pass_fds=(other.fileno(),), env=env)
        self.started = time.monotonic()
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.02, self._tick, clock=steady)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _trip(self, reason):
        if not self.fault:
            self.fault = reason
            self.get_logger().error(f'FLOW stopped ({reason}). Restart the simulation to reset.')
            self.diag.publish(String(data=reason))

    def _command(self, msg):
        self.cmd = msg.linear.x, msg.linear.y, msg.angular.z
        reason = command_fault(self.cmd, (.63 + 1e-12, 1.2))
        if reason:
            self._trip(reason)
        self.stale.feed(self._now())

    def _target(self, msg):
        self.target = to_i2rt(msg.data, self.rail.offset)
        self.request.feed(self._now())

    def _state(self, msg):
        # Only the existing clearance-checked controller authorizes motion.
        self.authorized = msg.moving and msg.owner == 'NAVIGATION'
        self.permission.feed(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def _velocity(self, now):
        if self.rail and self.authorized:
            if self.feedback is None or self.permission.must_zero(now):
                return (*STOP, 0.)
            pos, _, top, bottom = self.feedback
            speed = self.rail.velocity(
                pos, self.target, top_limit=bool(top), bottom_limit=bool(bottom),
                stroke_clear=True, fresh=not self.request.must_zero(now))
            return (*STOP, speed)
        return (*(STOP if self.stale.must_zero(now) else self.cmd), 0.)

    def _receive(self, packet, wall):
        if not packet:
            raise ConnectionError('link closed')
        lines = packet.decode('ascii').splitlines()
        kind, values = decode(lines[0])
        if kind == 'FAULT':
            self._trip(values[0])
            return
        if kind != 'ODOM' or len(lines) != (2 if self.rail else 1):
            raise ValueError('bad feedback')
        if self.link.latched:
            return  # a late reply must not become a new EKF measurement
        if self.rail:
            kind, rail = decode(lines[1])
            if kind != 'RAIL' or any(v not in (0., 1.) for v in rail[2:]):
                raise ValueError('bad rail state')
            self.rail.homed = True  # link sends RAIL only after calibration
            self.feedback = rail
        if self.link.stamp is None:
            self.get_logger().info('FLOW loopback connected, publishing wheel body velocities')
        self.pending = False
        self.link.feed(wall)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = values[3:]
        self.odom.publish(msg)  # existing simulation covariance node feeds the EKF

    def _tick(self):
        wall = time.monotonic()
        if self.link.stamp is not None and self.link.must_zero(wall):
            self._trip('link_timeout')
        if self.link.stamp is None and wall - self.started > 15.:
            self._trip('startup_timeout')
        try:
            while True:
                packet = self.sock.recv(1024)
                if not packet:
                    self._trip('link_exited')
                    return
                self._receive(packet, wall)
        except BlockingIOError:
            pass
        except (OSError, ValueError, IndexError):
            self._trip('invalid_link_feedback')
        if self.process.poll() is not None:
            self._trip('link_exited')
            return
        if self.pending and not self.fault:
            return
        try:
            self.pending = True
            if self.fault or self.link.stamp is None:
                self.sock.send(b'ZERO\n')
            else:
                self.sock.send(encode('CMD', *self._velocity(self._now())).encode('ascii'))
        except OSError:
            self._trip('link_write_failed')

    def close(self):
        """Disconnect the sole sender and wait for its zero command."""
        self.sock.close()
        try:
            self.process.wait(timeout=1.)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=2.)


def main():
    """Run the simulation bridge."""
    rclpy.init()
    bridge = Bridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()
        bridge.destroy_node()
        rclpy.try_shutdown()
