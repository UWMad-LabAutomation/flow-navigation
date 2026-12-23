# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Republish Gazebo's simulation clock at a lower rate.

Gazebo steps every 5 ms in the lab (200 Hz) and every one of those steps reaches each
sim-time node as a /clock message. In Python nodes that is a large share of a core each.
This relay forwards the latest clock message unchanged whenever the simulation time has
advanced by one period, so the time is never invented or advanced early: it only
arrives in coarser steps. Pause, restart and backward jumps pass through at once.
Simulation only. Hardware nodes run on the wall clock and never use this.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockThrottle:
    """Decide which simulation times to forward, from simulation time alone."""

    def __init__(self, hz):
        """Forward at most hz messages per simulated second."""
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError('clock rate must be positive')
        self.period = round(1e9 / hz)
        self.last = self.previous = None

    def accept(self, ns):
        """Return True if a clock of ns nanoseconds should be forwarded."""
        reset = self.previous is not None and ns < self.previous
        self.previous = ns
        if self.last is None or reset or ns - self.last >= self.period:
            self.last = ns
            return True
        return False


class ClockRelay(Node):
    """Forward /clock_raw to /clock at a fixed simulated rate."""

    def __init__(self):
        """Declare parameters and connect the topics."""
        super().__init__('clock_relay')
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('input_topic', '/clock_raw')
        self.declare_parameter('output_topic', '/clock')
        self.throttle = ClockThrottle(float(self.get_parameter('rate').value))
        self.out = self.create_publisher(
            Clock, self.get_parameter('output_topic').value, QoSProfile(depth=10))
        # Best effort matches a publisher of either reliability.
        self.create_subscription(
            Clock, self.get_parameter('input_topic').value, self._relay,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _relay(self, msg):
        if self.throttle.accept(msg.clock.sec * 1_000_000_000 + msg.clock.nanosec):
            self.out.publish(msg)


def main():
    """Run the clock relay."""
    rclpy.init()
    node = ClockRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
