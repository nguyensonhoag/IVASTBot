#!/usr/bin/env python3
"""
Scan Filter Node — Filters laser scan points that hit the robot body.
Subscribes to /scan_raw, publishes /scan with self-scan points removed.
Works directly in laser frame coordinates for simplicity.

The base_link → laser transform is looked up from TF once at startup
(driven by the URDF in bringup), so the footprint mask stays in sync
with the URDF. The lidar_x / lidar_y / lidar_yaw parameters are used
only as a fallback when TF isn't available.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

import tf2_ros
from tf2_ros import Buffer, TransformListener


def _yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Z-axis yaw from a quaternion, assuming roll = pitch = 0."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter_node')

        # Robot footprint (meters) — centered on base_link
        self.declare_parameter('footprint_x', 0.50)
        self.declare_parameter('footprint_y', 0.50)
        self.declare_parameter('padding', 0.03)

        # Static TF frames used to align the footprint mask with the robot.
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('laser_frame', 'laser')
        self.declare_parameter('tf_timeout_s', 5.0)

        # Fallback lidar pose (used only if TF lookup fails). Should match the
        # `lidar_joint` origin in bringup/urdf/ivastbot.urdf.xacro.
        self.declare_parameter('lidar_x', 0.235)
        self.declare_parameter('lidar_y', -0.0187)
        self.declare_parameter('lidar_yaw', math.pi)

        fp_x = self.get_parameter('footprint_x').value
        fp_y = self.get_parameter('footprint_y').value
        padding = self.get_parameter('padding').value

        # Half dimensions with padding
        self.half_x = fp_x / 2.0 + padding
        self.half_y = fp_y / 2.0 + padding

        # Resolve lidar pose: prefer TF (URDF-driven), fall back to params.
        self.lidar_x, self.lidar_y, self.lidar_yaw, source = self._resolve_lidar_pose()
        self.cos_yaw = math.cos(self.lidar_yaw)
        self.sin_yaw = math.sin(self.lidar_yaw)

        # Subscribe directly to /scan_raw, publish to /scan
        self.sub = self.create_subscription(
            LaserScan, '/scan_raw', self.scan_callback, 10)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)

        self.get_logger().info(
            f'Scan filter: footprint={fp_x}x{fp_y}m + {padding}m padding, '
            f'lidar@({self.lidar_x:.4f}, {self.lidar_y:.4f}) yaw={self.lidar_yaw:.4f} '
            f'(source: {source})'
        )
        self.get_logger().info('Subscribing /scan_raw -> publishing /scan')

    def _resolve_lidar_pose(self):
        """Return (lx, ly, yaw, source) of laser frame in base_link."""
        base_frame = self.get_parameter('base_frame').value
        laser_frame = self.get_parameter('laser_frame').value
        timeout = float(self.get_parameter('tf_timeout_s').value)

        buf = Buffer()
        TransformListener(buf, self)

        # Spin a few times so the listener gets the static transform.
        deadline = self.get_clock().now().nanoseconds + int(timeout * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < deadline:
            try:
                t = buf.lookup_transform(base_frame, laser_frame, rclpy.time.Time())
                tr = t.transform
                yaw = _yaw_from_quaternion(
                    tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w
                )
                return tr.translation.x, tr.translation.y, yaw, 'TF'
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().warn(
            f'TF {base_frame}->{laser_frame} unavailable after {timeout}s, '
            f'using parameter fallback.'
        )
        return (
            self.get_parameter('lidar_x').value,
            self.get_parameter('lidar_y').value,
            self.get_parameter('lidar_yaw').value,
            'param fallback',
        )

    def scan_callback(self, msg: LaserScan):
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max
        filtered.ranges = list(msg.ranges)
        filtered.intensities = list(msg.intensities) if msg.intensities else []

        cos_y = self.cos_yaw
        sin_y = self.sin_yaw
        hx = self.half_x
        hy = self.half_y
        lx_off = self.lidar_x
        ly_off = self.lidar_y
        r_min = msg.range_min
        r_max = msg.range_max

        count_filtered = 0
        angle = msg.angle_min

        for i in range(len(filtered.ranges)):
            r = filtered.ranges[i]
            if r < r_min or r > r_max or math.isinf(r) or math.isnan(r):
                angle += msg.angle_increment
                continue

            # Point in laser frame
            px = r * math.cos(angle)
            py = r * math.sin(angle)

            # Transform to base_link frame
            bx = cos_y * px - sin_y * py + lx_off
            by = sin_y * px + cos_y * py + ly_off

            # Check if point is inside robot footprint box
            if -hx < bx < hx and -hy < by < hy:
                filtered.ranges[i] = float('inf')
                count_filtered += 1

            angle += msg.angle_increment

        self.pub.publish(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
