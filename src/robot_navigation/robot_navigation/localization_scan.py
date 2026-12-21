# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Gate AMCL observations against the static map, leaving /scan untouched."""

from array import array
from collections import deque
from copy import deepcopy
import math

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def yaw(q):
    """Get planar rotation from a normalized quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class WallMap:
    """Use a small metric neighborhood of occupied cells as the endpoint gate."""

    def __init__(self, grid, tolerance):
        """Precompute the search disk once per static map."""
        self.info = grid.info
        self.frame_id = grid.header.frame_id
        radius = tolerance / grid.info.resolution
        cells = math.ceil(radius)
        height, width = grid.info.height, grid.info.width
        data = np.asarray(grid.data, dtype=np.int8).reshape(height, width)
        # Shift the occupied mask over the same metric disk for every endpoint.
        # False padding prevents walls from wrapping around the map edges.
        occupied = np.pad(data >= 65, cells)
        self.near_wall = np.zeros(data.shape, dtype=bool)
        for dy in range(-cells, cells + 1):
            for dx in range(-cells, cells + 1):
                if dx*dx + dy*dy <= radius**2 + 1e-6:
                    i, j = cells + dx, cells + dy
                    self.near_wall |= occupied[j:j+height, i:i+width]
        self.near_wall &= data >= 0

    def matches(self, x, y):
        """Reject unknown and off-map endpoints even beside a wall."""
        info = self.info
        i, j = math.floor(x / info.resolution), math.floor(y / info.resolution)
        if not (0 <= i < info.width and 0 <= j < info.height):
            return False
        return bool(self.near_wall[j, i])

    def gate(self, scan, transform, min_hits):
        """Project measured endpoints into grid coordinates at the scan timestamp."""
        origin = self.info.origin
        angle = yaw(origin.orientation)
        dx = transform.translation.x - origin.position.x
        dy = transform.translation.y - origin.position.y
        x = dx * math.cos(angle) + dy * math.sin(angle)
        y = dy * math.cos(angle) - dx * math.sin(angle)
        start = yaw(transform.rotation) - angle + scan.angle_min
        result = deepcopy(scan)
        hits = 0
        for i, distance in enumerate(scan.ranges):
            theta = start + i * scan.angle_increment
            if (math.isfinite(distance) and scan.range_min <= distance < scan.range_max and
                    self.matches(x + distance * math.cos(theta), y + distance * math.sin(theta))):
                hits += 1
            else:
                result.ranges[i] = math.inf
        if hits < min_hits:
            result.ranges = array('f', [math.inf]) * len(scan.ranges)
        return result


def without_hits(scan):
    """Keep timing and odometry updates while giving AMCL no wall evidence."""
    result = deepcopy(scan)
    result.ranges = array('f', [math.inf]) * len(scan.ranges)
    return result


class LocalizationScan(Node):
    """Wait briefly for time-aligned TF without blocking subscriptions."""

    def __init__(self):
        """Subscribe to the static occupancy map and raw camera scan."""
        super().__init__('localization_scan')
        self.tolerance = self.declare_parameter('wall_tolerance', 0.15).value
        self.min_hits = self.declare_parameter('min_wall_hits', 8).value
        if not 0 < self.tolerance <= 0.5 or self.min_hits < 1:
            raise ValueError('Expected wall_tolerance in (0, 0.5] and min_wall_hits >= 1')
        self.walls = None
        self.pending = deque(maxlen=10)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(LaserScan, 'scan_localization', 5)
        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.02, self.drain)

    def on_map(self, grid):
        """Refresh wall geometry when map_server replaces the map."""
        self.walls = WallMap(grid, self.tolerance)
        self.pending.clear()

    def on_scan(self, scan):
        """Queue the original stamp, including when EKF TF arrives slightly later."""
        self.pending.append(scan)
        self.drain()

    def drain(self):
        """Never substitute a latest pose or raw obstacle scan for missing TF."""
        while self.pending:
            scan = self.pending[0]
            stamp = Time.from_msg(scan.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if age > 0.3 or age < -0.3 or not stamp.nanoseconds:
                self.pending.popleft()
                continue
            try:
                if self.walls is None:
                    return
                tf = self.buffer.lookup_transform(
                    self.walls.frame_id, scan.header.frame_id, stamp)
            except TransformException:
                if age < 0.12:
                    return
                # AMCL itself produces map -> odom after the first scan. Break
                # that startup dependency without treating a cylinder as a wall.
                result = without_hits(scan)
            else:
                result = self.walls.gate(scan, tf.transform, self.min_hits)
            self.pending.popleft()
            self.publisher.publish(result)


def main(args=None):
    """Run the dedicated AMCL scan publisher."""
    rclpy.init(args=args)
    node = LocalizationScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
