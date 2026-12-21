# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Shared mode delivery, dock geometry and map poses for rail operations."""

import math

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformException
import yaml


MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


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
    return docks


def dock_error(dock, pose):
    """Return position error (m) and absolute wrapped yaw error (rad) to a dock."""
    x, y, yaw = pose
    return (math.hypot(x - dock['x'], y - dock['y']),
            abs(math.remainder(yaw - dock['yaw'], 2 * math.pi)))


def map_pose(node):
    """Look up the latest base pose in the configured map frame, or report why it is absent."""
    try:
        transform = node.tf.lookup_transform(
            node.get_parameter('map_frame').value, node.get_parameter('base_frame').value,
            Time()).transform
    except TransformException as error:
        return None, f'no map pose: {error}'
    q = transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (transform.translation.x, transform.translation.y, yaw), ''
