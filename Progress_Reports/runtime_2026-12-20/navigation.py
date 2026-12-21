# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.
"""Offline callbacks with ROS messages and local stand-ins for TF and publishing."""

from collections import deque
import math
import resource
import sys
from time import perf_counter_ns, process_time_ns
import tracemalloc
from types import SimpleNamespace

from geometry_msgs.msg import Transform
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from robot_navigation.localization_scan import LocalizationScan, WallMap
from robot_navigation.rail_clearance import RailClearance
from sensor_msgs.msg import LaserScan


def measure(label, action, count=500):
    """Time a warmed callback and measure allocations in a separate pass."""
    for i in range(30):
        action(i)
    samples = []
    cpu = process_time_ns()
    for i in range(count):
        start = perf_counter_ns()
        action(i)
        samples.append((perf_counter_ns() - start) / 1000)
    cpu = (process_time_ns() - cpu) / (1000 * count)
    samples.sort()
    tracemalloc.start()
    for i in range(10):
        action(i)
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    print(label, 'median_us', samples[count//2], 'p95_us', samples[int(.95*count)-1],
          'cpu_us', round(cpu, 3), 'peak_bytes', peak)


def main(path):
    """Run the scan, map replacement and rail workloads without starting ROS nodes."""
    grid = OccupancyGrid()
    grid.info.width, grid.info.height, grid.info.resolution = 197, 283, .05
    grid.info.origin.orientation.w = 1.
    grid.data = [100 if i % 197 == 100 else 0 for i in range(197*283)]
    tf = Transform()
    tf.translation.x, tf.translation.y, tf.rotation.w = 2., 5., 1.
    scans = []
    for phase in range(8):
        scan = LaserScan()
        scan.header.stamp.sec = 17
        scan.header.frame_id = 'camera_scan_frame'
        scan.range_min, scan.range_max = .25, 6.
        scan.angle_min, scan.angle_increment = -math.pi/4, math.pi/360
        scan.ranges = [
            7. if (i + phase) % 2 else
            (1. if (i + phase) % 6 == 0 or phase == 7 else
             3.025 / math.cos(scan.angle_min + i*scan.angle_increment))
            for i in range(181)]
        scans.append(scan)
    stamp = Time.from_msg(scan.header.stamp)
    clock = SimpleNamespace(now=lambda: stamp)
    result = SimpleNamespace(transform=tf)
    node = SimpleNamespace(
        pending=deque(maxlen=10), get_clock=lambda: clock,
        buffer=SimpleNamespace(lookup_transform=lambda *args: result),
        publisher=SimpleNamespace(publish=lambda msg: None),
        walls=WallMap(grid, .15), min_hits=8)
    node.drain = lambda: LocalizationScan.drain(node)
    measure('scan', lambda i: LocalizationScan.on_scan(node, scans[i % 8]))
    measure('map', lambda i: WallMap(grid, .15), 50)
    rail = RailClearance(path)
    print('sweep', rail.blocked(-2.6, .9, -math.pi/2, -.2, 0) is not None)
    measure('rail', lambda i: rail.blocked(-2.6, .9, -math.pi/2, -.2*(i % 50)/50, 0))
    print('rss_KiB', resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


if __name__ == '__main__':
    main(sys.argv[1])
