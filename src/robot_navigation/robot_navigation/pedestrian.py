# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Yield to compact depth returns in a corridor. No model names or actor poses."""

from collections import deque
import math

from geometry_msgs.msg import Point32, PolygonStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from robot_navigation.localization_scan import WallMap, yaw
from sensor_msgs.msg import LaserScan
import tf2_ros


def axes(heading):
    """Return forward and left unit vectors in the map frame."""
    c, s = math.cos(heading), math.sin(heading)
    return np.array([c, s]), np.array([-s, c])


class CorridorMap:
    """Find two parallel boundaries from the supplied occupancy grid."""

    def __init__(self, grid, live):
        info = grid.info
        self.frame = grid.header.frame_id
        self.origin = np.array([info.origin.position.x, info.origin.position.y])
        self.matrix = np.array(axes(yaw(info.origin.orientation))).T / info.resolution
        self.data = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
        # A live mapper may already have integrated the pedestrian. In that
        # case require movement over time instead of subtracting the map.
        self.static = None if live else WallMap(grid, .13).near_wall

    def indices(self, points):
        """Index the map and distinguish outside cells from valid samples."""
        cols, rows = np.floor((points-self.origin) @ self.matrix).astype(int).T
        h, w = self.data.shape
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        return rows.clip(0, h-1), cols.clip(0, w-1), inside

    def clusters(self, scan, camera):
        """Group adjacent beams in world coordinates, excluding known static surfaces."""
        ranges = np.asarray(scan.ranges)
        keep = np.isfinite(ranges) & (ranges >= scan.range_min)
        keep &= ranges < min(scan.range_max, 5.5)
        angles = camera[2] + scan.angle_min + np.flatnonzero(keep)*scan.angle_increment
        points = camera[:2] + np.column_stack((np.cos(angles), np.sin(angles)))*ranges[keep, None]
        if self.static is not None:
            r, c, inside = self.indices(points)
            points = points[inside & (self.data[r, c] == 0) & ~self.static[r, c]]
        cuts = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > .19) + 1
        for group in np.split(points, cuts):
            if len(group) < 3:
                continue
            span = np.linalg.norm(np.ptp(group, axis=0))
            if .15 <= span <= .83:
                yield group.mean(axis=0)

    def corridor(self, base, heading):
        """Fit parallel walls near the travel direction. Never count unknown as clearance."""
        best = None
        offsets = np.arange(.05, 3.26, .05)
        samples = np.arange(-.25, 2.76, .25)
        # Allow the base to be turning when the observation arrives.
        for angle in heading + np.deg2rad(np.arange(-35, 36, 5)):
            forward, left = axes(angle)
            line = base + samples[:, None]*forward
            rays = line[None, :, None, :] + np.array([-1., 1.])[:, None, None, None] * (
                offsets[:, None]*left)
            r, c, inside = self.indices(rays.reshape(-1, 2))
            cells = np.where(inside, self.data[r, c], -1).reshape(rays.shape[:-1])
            ends = (cells != 0).argmax(axis=2)
            hit = np.take_along_axis(cells, ends[:, :, None], axis=2)[:, :, 0] >= 65
            if min(hit.sum(axis=1)) < 6:
                continue
            walls = np.array([np.median(offsets[e[m]]) for e, m in zip(ends, hit)])
            if not 1.75 <= sum(walls) <= 3.25:
                continue
            residual = np.abs(offsets[ends] - walls[:, None])
            score = (hit & (residual < .105)).sum(axis=1)
            if min(score) < 6:
                continue
            rank = score.sum() - residual[hit].clip(0, .2).sum()
            if best is None or rank > best[0]:
                best = rank, forward, left, base @ left - walls[0], base @ left + walls[1]
        return None if best is None else best[1:]


class Encounter:
    """Keep a passing side stable through partial occlusion and limit closing speed."""

    def __init__(self):
        self.history = deque(maxlen=32)
        self.person = self.lane = None
        self.last = -math.inf
        self.speed = math.inf

    def observe(self, grid, stamp, base, heading, candidates):
        """Return the current pedestrian-side rectangle or an empty list."""
        if stamp < self.last or stamp-self.last > 3.:
            self.person = self.lane = None
        if self.history and stamp < self.history[-1][0]:
            self.history.clear()
        while self.history and stamp-self.history[0][0] > .5:
            self.history.popleft()
        matches = []
        if self.history and stamp-self.history[0][0] >= .25:
            ago, previous = self.history[0]
            for point in candidates:
                distance = min((np.linalg.norm(point-p) for p in previous), default=math.inf)
                if (distance <= 1.8*(stamp-ago) + .06
                        and (grid.static is not None or distance > .1)):
                    matches.append(point)
        self.history.append((stamp, candidates))
        if self.person is not None:
            matches.extend(p for p in candidates if np.linalg.norm(p-self.person) < .3)
        if matches:
            point = min(matches, key=lambda p: np.linalg.norm(p-base))
            if self.person is None or np.linalg.norm(point-self.person) > .65:
                self.lane = None
            if self.lane is None:
                walls = grid.corridor(base, heading)
                if walls is not None:
                    forward, left, low, high = walls
                    lateral = point @ left
                    # Positive transverse direction always points to the pedestrian's side.
                    if lateral < (low+high)/2:
                        left, low, high, lateral = -left, -high, -low, -lateral
                    if low < lateral < high and lateral-low >= 1.6:
                        self.lane = forward, left, low, high
            self.last, self.person = stamp, point
        self.speed = math.inf
        if self.person is None:
            return []
        delta = self.person - base
        distance = np.linalg.norm(delta)
        if self.lane is None:
            # No trustworthy pair of walls. Let the ordinary obstacle layers
            # handle the area and stop if it would be unsafe to close the gap.
            self.speed = 0. if distance < 1.30 else .18
            return []
        forward, toward, low, high = self.lane
        side = float(delta @ toward)
        along = float(delta @ forward)
        if along < -.65:
            self.person = self.lane = None
            return []
        self.speed = .19 if side >= 1.25 else .13
        if distance < 1.30 or (along < 1.50 and side < 1.03):
            self.speed = 0.
        # Leave at least 1.10 m between the reservation and the far wall.
        # The real scan, swept footprint checks and inflation remain in force.
        edge = max(low+1.10, self.person @ toward - .74)
        if edge >= high:
            return []
        start = -.45 if base @ toward < edge-.58 else .85
        # Reserve the approaching lane locally. Extending a synthetic obstacle
        # to a distant route endpoint can invalidate the goal and delay yielding.
        end = min(3.25, max(1.4, along+.65))
        origin = base @ forward
        return [(origin+x)*forward + y*toward
                for x, y in ((start, edge), (end, edge), (end, high), (start, high))]


class PassingObserver:
    """Use timestamped scan TF and publish temporary exclusions to both costmaps."""

    def __init__(self, node, live):
        self.node, self.live = node, live
        self.buffer = getattr(node, 'tf', None)
        if self.buffer is None:
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, node)
        self.zone = node.create_publisher(PolygonStamped, '/navigation/passing_zone', 1)
        self.track = Encounter()
        self.grid = None
        self.pending = deque(maxlen=10)
        self.active = False
        node.create_subscription(OccupancyGrid, '/map', self._map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)

    def _map(self, msg):
        if (msg.header.frame_id and msg.info.resolution > 0 and msg.info.width and msg.info.height
                and len(msg.data) == msg.info.width*msg.info.height):
            self.grid = CorridorMap(msg, self.live)

    def _scan(self, msg):
        self.pending.append(msg)
        self.process()

    def process(self):
        """Give the EKF a short window to publish the pose for this exposure."""
        if self.grid is None or not self.pending:
            return
        now = self.node.get_clock().now()
        # At 30 Hz the EKF can lag by more than a frame. Keep the newest
        # exposure with valid TF and leave later exposures queued.
        for scan in reversed(self.pending):
            stamp = Time.from_msg(scan.header.stamp)
            if not -.05 <= (now-stamp).nanoseconds * 1.e-9 <= .3:
                continue
            try:
                camera = self.buffer.lookup_transform(
                    self.grid.frame, scan.header.frame_id, stamp).transform
                pose = self.buffer.lookup_transform(self.grid.frame, 'base_link', stamp).transform
                break
            except tf2_ros.TransformException:
                continue
        else:
            return
        while self.pending.popleft() is not scan:
            pass
        base = np.array([pose.translation.x, pose.translation.y])
        origin = (camera.translation.x, camera.translation.y, yaw(camera.rotation))
        candidates = list(self.grid.clusters(scan, origin))
        corners = self.track.observe(self.grid, stamp.nanoseconds*1.e-9, base,
                                     yaw(pose.rotation), candidates)
        if corners or self.active:
            msg = PolygonStamped()
            msg.header.frame_id, msg.header.stamp = self.grid.frame, scan.header.stamp
            msg.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in corners]
            self.zone.publish(msg)
        if corners and not self.active:
            self.node.get_logger().info('Yielding to a depth obstacle on the opposite lane',
                                        throttle_duration_sec=3.)
        self.active = bool(corners)
