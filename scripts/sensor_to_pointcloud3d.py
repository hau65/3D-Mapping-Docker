#!/usr/bin/env python3
"""
sensor_to_pointcloud3d.py
=========================
Converts 2D LiDAR (/scan_filtered) and 8 ultrasonic Range sensors (/ultrasonic/*)
into 3D PointCloud2 topics (/scan_cloud and /ultrasonic_cloud) for 3D mapping.
"""

import math
import struct
from typing import Dict, List, Optional, Tuple

import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField, Range
from std_msgs.msg import Header


SENSOR_NAMES = [
    'us_top_left',    'us_top_right',
    'us_mid_1_left',  'us_mid_1_right',
    'us_mid_2_left',  'us_mid_2_right',
    'us_bot_left',    'us_bot_right',
]

# Half-angle samples for ultrasonic FOV cone (0.2618 rad total -> +/- 0.1309 rad)
CONE_ANGLES_RAD = [0.0, -0.1309, -0.06545, 0.06545, 0.1309]


def transform_point(
    pt: Tuple[float, float, float],
    qx: float, qy: float, qz: float, qw: float,
    tx: float, ty: float, tz: float,
) -> Tuple[float, float, float]:
    """Rotate a 3D point by quaternion (qx, qy, qz, qw) and translate by (tx, ty, tz)."""
    px, py, pz = pt
    # q * p * q_conj
    ix =  qw * px + qy * pz - qz * py
    iy =  qw * py + qz * px - qx * pz
    iz =  qw * pz + qx * py - qy * px
    iw = -qx * px - qy * py - qz * pz

    rx = ix * qw + iw * -qx + iy * -qz - iz * -qy + tx
    ry = iy * qw + iw * -qy + iz * -qx - ix * -qz + ty
    rz = iz * qw + iw * -qz + ix * -qy - iy * -qx + tz
    return (rx, ry, rz)


_XYZ_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
]


def create_cloud_xyz32(header: Header, points: List[Tuple[float, float, float]]) -> PointCloud2:
    """Pack a list of (x, y, z) tuples into a sensor_msgs/PointCloud2."""
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = len(points)
    msg.fields = _XYZ_FIELDS
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    msg.data = b''.join(struct.pack('<fff', x, y, z) for x, y, z in points)
    return msg


class SensorToPointCloud3D(Node):
    """Projects 2D LaserScan and 8 ultrasonic Range sensors into 3D PointCloud2."""

    def __init__(self):
        super().__init__('sensor_to_pointcloud3d')

        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('enable_cone_sampling', True)

        self.target_frame = self.get_parameter('target_frame').value
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.enable_cone = bool(self.get_parameter('enable_cone_sampling').value)

        # LiDAR projection
        self.scan_cloud_pub = self.create_publisher(PointCloud2, '/scan_cloud', 10)
        self.create_subscription(LaserScan, '/scan_filtered', self._scan_cb, 10)

        # Ultrasonic TF + Range buffers
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.latest_ranges: Dict[str, Optional[float]] = {n: None for n in SENSOR_NAMES}

        for name in SENSOR_NAMES:
            self.create_subscription(
                Range,
                f'/ultrasonic/{name}',
                lambda msg, n=name: self._range_cb(msg, n),
                10,
            )

        self.us_cloud_pub = self.create_publisher(PointCloud2, '/ultrasonic_cloud', 10)
        self.create_timer(1.0 / rate_hz, self._publish_ultrasonic_cloud)

        self.get_logger().info(
            'sensor_to_pointcloud3d started: '
            '/scan_filtered -> /scan_cloud, /ultrasonic/* -> /ultrasonic_cloud'
        )

    def _scan_cb(self, msg: LaserScan):
        """Project 2D LaserScan into 3D PointCloud2 in laser_frame."""
        points: List[Tuple[float, float, float]] = []
        angle = msg.angle_min
        for r in msg.ranges:
            if msg.range_min <= r <= msg.range_max and math.isfinite(r):
                points.append((r * math.cos(angle), r * math.sin(angle), 0.0))
            angle += msg.angle_increment

        cloud = create_cloud_xyz32(msg.header, points)
        self.scan_cloud_pub.publish(cloud)

    def _range_cb(self, msg: Range, name: str):
        """Store valid finite ultrasonic range readings."""
        if msg.min_range <= msg.range <= msg.max_range and math.isfinite(msg.range):
            self.latest_ranges[name] = float(msg.range)
        else:
            self.latest_ranges[name] = None

    def _sample_local_points(self, r: float) -> List[Tuple[float, float, float]]:
        """Generate 3D point(s) in the ultrasonic sensor's local +X frame."""
        if not self.enable_cone:
            return [(r, 0.0, 0.0)]

        pts: List[Tuple[float, float, float]] = [(r, 0.0, 0.0)]
        for a in CONE_ANGLES_RAD[1:]:
            ca = r * math.cos(a)
            sa = r * math.sin(a)
            pts.append((ca, sa, 0.0))
            pts.append((ca, 0.0, sa))
        return pts

    def _publish_ultrasonic_cloud(self):
        """Transform all valid ultrasonic readings into target_frame and publish PointCloud2."""
        points_3d: List[Tuple[float, float, float]] = []

        for name in SENSOR_NAMES:
            r = self.latest_ranges[name]
            if r is None:
                continue

            source_frame = f'{name}_link'
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    source_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.05),
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                continue

            t = tf.transform.translation
            q = tf.transform.rotation
            for pt in self._sample_local_points(r):
                points_3d.append(
                    transform_point(pt, q.x, q.y, q.z, q.w, t.x, t.y, t.z)
                )

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.target_frame
        cloud = create_cloud_xyz32(header, points_3d)
        self.us_cloud_pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = SensorToPointCloud3D()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
