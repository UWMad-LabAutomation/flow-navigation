# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Shared mode delivery, dock geometry and map poses for rail operations."""

import math
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robot_navigation.rail_motion import stroke_from_height
from tf2_ros import TransformException
import yaml


MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def make_side_node(name):
    """
    Return a wall-time node for blocking action code, so it never sees /clock.

    A sim-time node gets every /clock message (about 200 per second) through its own
    executor. Under a MultiThreadedExecutor in Python that costs a whole core, so the
    blocking action server and clients live on this node and the sim-time node keeps
    a single-threaded executor. The two nodes share state by plain attribute access.
    """
    return Node(name, use_global_arguments=False, parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, False)])


def spin_with_side_node(node, threads):
    """Spin node on this thread and node.side on a pool of threads until shutdown."""
    main = SingleThreadedExecutor()
    main.add_node(node)
    side = MultiThreadedExecutor(num_threads=threads)
    side.add_node(node.side)
    threading.Thread(target=side.spin, daemon=True).start()
    try:
        main.spin()
    except KeyboardInterrupt:
        pass
    finally:
        side.shutdown()
        main.shutdown()
        node.side.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


def load_docks(path):
    """Read named dock poses: x, y, yaw, tolerances and the rail range they must clear."""
    with open(path) as stream:
        docks = yaml.safe_load(stream)['docks']
    for name, dock in docks.items():
        for key in ('x', 'y', 'yaw'):
            if not math.isfinite(float(dock[key])):
                raise ValueError(f'Dock {name} has a non-finite {key}')
        dock.setdefault('position_tolerance', .05)
        dock.setdefault('yaw_tolerance', .05)
        if not (0. < dock['position_tolerance'] < math.inf
                and 0. < dock['yaw_tolerance'] <= math.pi):
            raise ValueError(f'Dock {name} has an invalid tolerance')
    return docks


def dock_error(dock, pose):
    """Return position error (m) and absolute wrapped yaw error (rad) to a dock."""
    x, y, yaw = pose
    return (math.hypot(x - dock['x'], y - dock['y']),
            abs(math.remainder(yaw - dock['yaw'], 2 * math.pi)))


def dock_aligned(dock, pose):
    """Require both stop tolerances at the same pose, including after rail motion."""
    distance, yaw = dock_error(dock, pose)
    return distance <= dock['position_tolerance'] and yaw <= dock['yaw_tolerance']


def dock_sweep_blocked(node, dock, pose, *, planned=False):
    """Check the whole stop region before driving and the measured pose once stopped."""
    low, high = (None if h is None else stroke_from_height(h, node.offset)
                 for h in dock.get('rail_range', (None, None)))
    tolerance = (dock['position_tolerance'], dock['yaw_tolerance']) if planned else (0., 0.)
    return node.clearance.rail_sweep_blocked(*pose, low, high, node.zero, tolerance=tolerance)


def map_pose(node):
    """Look up the latest base pose in the configured map frame, or report why it is absent."""
    try:
        stamped = node.tf.lookup_transform(
            node.get_parameter('map_frame').value, node.get_parameter('base_frame').value,
            Time())
    except TransformException as error:
        return None, f'no map pose: {error}'
    age = (node.get_clock().now() - Time.from_msg(stamped.header.stamp)).nanoseconds
    if not -50_000_000 <= age < 500_000_000:
        return None, 'stale or future map pose'
    transform = stamped.transform
    q = transform.rotation
    if not (math.isfinite(transform.translation.x) and math.isfinite(transform.translation.y)
            and math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1., abs_tol=.001)):
        return None, 'invalid map pose'
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (transform.translation.x, transform.translation.y, yaw), ''
