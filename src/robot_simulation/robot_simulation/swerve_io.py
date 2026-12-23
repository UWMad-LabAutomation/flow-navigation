# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Private clock and actuator channel between simulated sensors and the drive model."""

import socket
import struct
import subprocess

# One ROS clock stamp per batch, one achieved body twist and joint position in reply.
STAMP = struct.Struct('<q')
STATE = struct.Struct('<dddd')


def run_clock(server, offset, fd):
    """Keep the fixed-step server independent of ROS and any client connection."""
    with socket.socket(fileno=fd) as channel:
        channel.send(b'ready')
        channel.settimeout(.25)
        while not server.stop.is_set():
            try:
                data = channel.recv(STAMP.size)
            except TimeoutError:
                continue
            if not data:
                return
            ns, = STAMP.unpack(data)
            with server.lock:
                model = server.model
                model.advance(ns)
                result = STATE.pack(*model.achieved, model.rail.position - offset)
            channel.send(result)


class DriveIO:
    """Share the measurement node's ROS clock instead of subscribing a second time."""

    def __init__(self, node, python):
        """Start the emulator with a private socket, separate from the client link."""
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float64

        self.clock = node.get_clock()
        self.twist = Twist()
        self.joint = Float64()
        self.base = node.create_publisher(Twist, '/swerve/achieved', 1)
        self.lift = node.create_publisher(Float64, '/swerve/joint_position', 1)
        self.last = None
        self.channel, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        profile = node.declare_parameter('profile', 'shipped_launch').value
        offset = node.declare_parameter('offset', 0.).value
        stroke = node.declare_parameter('stroke', 1.).value
        self.rail = node.declare_parameter('rail_enabled', False).value
        with child:
            self.process = subprocess.Popen([
                python, '-m', 'robot_simulation.swerve_server',
                '--clock-fd', str(child.fileno()), '--profile', profile,
                '--offset', str(offset), '--stroke', str(stroke)], pass_fds=(child.fileno(),))
        node.get_logger().info(f'Swerve emulator PID {self.process.pid}')
        # Let the child initialize before the first clock sample. No motion before ready.
        self.channel.settimeout(12.)
        if self.channel.recv(16) != b'ready':
            raise RuntimeError('swerve emulator startup failed')
        self.channel.settimeout(.25)
        # Batch two 5 ms control ticks per Gazebo update, more after a clock stall.
        node.create_timer(.010, self._sample)

    def _sample(self):
        stamp = self.clock.now().nanoseconds
        if self.last is not None and stamp < self.last_stamp:
            self.last = None
        self.last_stamp = stamp
        self.channel.send(STAMP.pack(stamp))
        data = self.channel.recv(STATE.size)
        if not data:
            raise RuntimeError('swerve emulator stopped')
        vx, vy, wz, position = STATE.unpack(data)
        # Repeat held commands too, so newly connected Gazebo subscribers catch up.
        if self.last is None or self.last[:3] != (vx, vy, wz) or stamp >= self.refresh:
            self.twist.linear.x, self.twist.linear.y, self.twist.angular.z = vx, vy, wz
            self.base.publish(self.twist)
        if self.rail and (self.last is None or self.last[3] != position or stamp >= self.refresh):
            self.joint.data = position
            self.lift.publish(self.joint)
        if self.last is None or stamp >= self.refresh:
            self.refresh = stamp + 100_000_000
        self.last = vx, vy, wz, position

    def close(self):
        """Disconnect the simulation clock and wait for the owned child."""
        self.channel.close()
        try:
            self.process.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=2.)
