# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Adapt the teammate's Orbbec depth and nvblox outputs for flat Nav2 navigation."""

from array import array
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool
import tf2_ros


def slice_grid(msg):
    """Convert signed distance in metres into a trinary map without freeing unseen cells."""
    w, h, res = msg.width, msg.height, msg.resolution
    if (not w or not h or len(msg.data) != w*h or not 0 < res < math.inf
            or not all(math.isfinite(v) for v in (msg.origin.x, msg.origin.y))):
        raise ValueError('invalid nvblox grid dimensions, resolution or origin')
    distance = np.asarray(msg.data, dtype=np.float32)
    # Treat a cell touching a surface anywhere within its half-diagonal as occupied.
    # Nav2 applies the footprint and inflation once, independently of this conversion.
    cells = np.where(distance <= res * math.sqrt(.5), 100, 0).astype(np.int8)
    cells[~np.isfinite(distance) | (distance == np.float32(msg.unknown_value))] = -1
    grid = OccupancyGrid()
    grid.header = msg.header
    info = grid.info
    info.width, info.height, info.resolution = w, h, float(res)
    info.origin.position.x, info.origin.position.y = float(msg.origin.x), float(msg.origin.y)
    info.origin.orientation.w = 1.
    grid.data = array('b', cells.tobytes())
    return grid


def image_metres(msg):
    """Read an optical-Z image, respecting row stride, byte order and ROS depth units."""
    if msg.encoding not in ('16UC1', '32FC1'):
        raise ValueError(f'unsupported depth encoding {msg.encoding}')
    mm = msg.encoding == '16UC1'
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + ('u2' if mm else 'f4'))
    if (not msg.width or not msg.height or msg.step < msg.width*dtype.itemsize or
            len(msg.data) != msg.height*msg.step):
        raise ValueError('invalid depth stride or buffer length')
    z = np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                   strides=(msg.step, dtype.itemsize))
    return z.astype(np.float32) * .001 if mm else z.astype(np.float32, copy=False)


class DepthProjection:
    """Cache calibrated pixel rays in a level plane at the actual camera position."""

    def __init__(self, info, tf):
        """Use the driver optical frame and script mount, including pitch and roll."""
        w, h = info.width, info.height
        k = np.array(info.k).reshape(3, 3)
        if not (w and h and k[0, 0] > 0 and k[1, 1] > 0 and np.isfinite(k).all()):
            raise ValueError('invalid depth intrinsics')
        v, u = np.indices((h, w), dtype=np.float32)
        if any(info.d):
            import cv2
            d = np.asarray(info.d, dtype=np.float64)
            if info.distortion_model not in ('plumb_bob', 'rational_polynomial') or (
                    len(d) not in (4, 5, 8, 12, 14) or not np.isfinite(d).all()):
                raise ValueError('unsupported depth distortion calibration')
            uv = cv2.undistortPoints(np.dstack((u, v)).reshape(-1, 1, 2), k, d)
            x, y = uv.reshape(h, w, 2).transpose(2, 0, 1)
        else:
            x, y = (u - k[0, 2])/k[0, 0], (v - k[1, 2])/k[1, 1]
        t, q = tf.translation, tf.rotation
        a, b, c, s = q.x, q.y, q.z, q.w
        if (not all(math.isfinite(f) for f in (t.x, t.y, t.z))
                or not math.isclose(a*a+b*b+c*c+s*s, 1., abs_tol=1e-4)):
            raise ValueError('invalid optical transform')
        # Transform [x, y, 1] from the optical frame to base_link.
        dx = (1-2*(b*b+c*c))*x + 2*(a*b-c*s)*y + 2*(a*c+b*s)
        dy = 2*(a*b+c*s)*x + (1-2*(a*a+c*c))*y + 2*(b*c-a*s)
        self.dz = (2*(a*c-b*s)*x + 2*(b*c+a*s)*y + 1-2*(a*a+b*b)).astype(np.float32)
        self.height = t.z
        self.xy = np.hypot(dx, dy).astype(np.float32)
        self.mount = TransformStamped()
        self.mount.header.frame_id = 'base_link'
        self.mount.child_frame_id = 'camera_scan_frame'
        self.mount.transform.translation.x = t.x
        self.mount.transform.translation.y = t.y
        self.mount.transform.translation.z = .22
        self.mount.transform.rotation.w = 1.
        self.increment = math.radians(.5)
        ids = np.rint(np.arctan2(dy, dx)/self.increment).astype(np.int32)
        self.first = int(ids.min())
        self.count = int(ids.max()) - self.first + 1
        # The optical calibration is constant. Sort once so each scan needs only a
        # gather and a segmented minimum, even for the full 848 x 480 driver image.
        bins = (ids - self.first).ravel()
        self.order = bins.argsort(kind='stable')
        self.used, self.starts = np.unique(bins[self.order], return_index=True)

    def scan(self, image):
        """Keep the nearest obstacle per ray. A clipped first hit cannot reveal a farther one."""
        z = image_metres(image)
        if z.shape != self.xy.shape:
            raise ValueError('depth image does not match camera_info')
        with np.errstate(invalid='ignore'):
            height = self.height + z*self.dz
            valid = np.isfinite(z) & (z > 0) & (height >= .10) & (height <= 1.80)
            ranges = np.full(self.count, np.inf, dtype=np.float32)
            depth = np.where(valid, z*self.xy, np.inf).ravel()
            ranges[self.used] = np.minimum.reduceat(depth[self.order], self.starts)
        msg = LaserScan()
        msg.header.stamp = image.header.stamp
        msg.header.frame_id = self.mount.child_frame_id
        msg.angle_min = self.first*self.increment
        msg.angle_max = (self.first + self.count - 1)*self.increment
        msg.angle_increment = self.increment
        msg.scan_time = 1./30.
        msg.range_min, msg.range_max = .25, 4.
        ranges[(ranges < msg.range_min) | (ranges > msg.range_max)] = np.inf
        msg.ranges = array('f', ranges.tobytes())
        return msg


class IsaacInputs(Node):
    """Receive native ROS messages. Keep the input streams and transform ownership separate."""

    def __init__(self):
        """Start the adapter with no camera driver, simulator, motor client or extra odom TF."""
        super().__init__('isaac_inputs')
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.static = tf2_ros.StaticTransformBroadcaster(self)
        self.projection = self.info = None
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 2)
        self.ready = self.create_publisher(Bool, '/isaac_inputs/ready', 1)
        self.seen = {}
        self.live = self.declare_parameter('live_grid', True).value
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', self._info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self._image,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/visual_slam/tracking/odometry', self._odom,
                                 qos_profile_sensor_data)
        if self.live:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
            topic = self.declare_parameter('grid_topic', '').value
            if topic:
                if self.resolve_topic_name(topic) == self.resolve_topic_name('/map'):
                    raise ValueError('grid_topic must be distinct from the /map output')
                self.create_subscription(OccupancyGrid, topic, self._grid, qos_profile_sensor_data)
            else:
                try:
                    from nvblox_msgs.msg import DistanceMapSlice
                except ImportError as error:
                    raise RuntimeError('Source the Isaac ROS nvblox_msgs overlay, supply an '
                                       'OccupancyGrid via grid_topic:= or use map:=file.yaml') \
                        from error
                self.create_subscription(DistanceMapSlice, '/nvblox_node/static_map_slice',
                                         self._slice, qos_profile_sensor_data)
        self.create_timer(.05, self._status)

    def _info(self, msg):
        if self.info is None or (self.info.header.frame_id != msg.header.frame_id
                                 or self.info.width != msg.width or self.info.height != msg.height
                                 or not np.array_equal(self.info.k, msg.k)
                                 or not np.array_equal(self.info.d, msg.d)
                                 or self.info.distortion_model != msg.distortion_model):
            self.info = msg
            self.projection = None

    def _image(self, msg):
        info = self.info
        if not info or not msg.header.frame_id or info.header.frame_id != msg.header.frame_id:
            self.seen.pop('scan', None)
            return
        try:
            if self.projection is None:
                transform = self.tf.lookup_transform('base_link', msg.header.frame_id,
                                                     Time.from_msg(msg.header.stamp))
                self.projection = DepthProjection(info, transform.transform)
                self.static.sendTransform(self.projection.mount)
            scan = self.projection.scan(msg)
        except (tf2_ros.TransformException, ValueError) as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=3.)
            self.seen.pop('scan', None)
            return
        self.scan_pub.publish(scan)
        if any(map(math.isfinite, scan.ranges)):
            self.seen['scan'] = Time.from_msg(msg.header.stamp)
        else:
            self.seen.pop('scan', None)

    def _odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and all(math.isfinite(f) for f in (p.x, p.y, p.z))
                and math.isclose(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w, 1., abs_tol=1e-3)):
            self.seen['odom'] = Time.from_msg(msg.header.stamp)
        else:
            self.seen.pop('odom', None)

    def _slice(self, msg):
        try:
            self._grid(slice_grid(msg))
        except ValueError as exc:
            self.seen.pop('grid', None)
            self.get_logger().error(str(exc), throttle_duration_sec=3.)

    def _grid(self, grid):
        info = grid.info
        p, q = info.origin.position, info.origin.orientation
        if (grid.header.frame_id != 'odom' or not math.isclose(info.resolution, .05, abs_tol=1e-6)
                or not all(math.isfinite(f) for f in (p.x, p.y))
                or (q.x, q.y, q.z, abs(q.w)) != (0., 0., 0., 1.)
                or not info.width or not info.height or len(grid.data) != info.width*info.height):
            self.get_logger().error('Expected a 5 cm grid in odom', throttle_duration_sec=3.)
            self.seen.pop('grid', None)
            return
        self.map_pub.publish(grid)
        self.seen['grid'] = Time.from_msg(grid.header.stamp)

    def _status(self):
        now = self.get_clock().now()
        try:
            tf = self.tf.lookup_transform('odom', 'base_link', Time())
            self.seen['tf'] = Time.from_msg(tf.header.stamp)
        except tf2_ros.TransformException:
            self.seen.pop('tf', None)
        required = {'scan': .35, 'odom': .3, 'tf': .3}
        if self.live:
            required['grid'] = 2.
        valid = all(k in self.seen and 0 <= (now-self.seen[k]).nanoseconds*1e-9 < limit
                    for k, limit in required.items())
        self.ready.publish(Bool(data=valid))


def main():
    """Adapt live camera or rosbag replay topics for Nav2."""
    rclpy.init()
    node = IsaacInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
