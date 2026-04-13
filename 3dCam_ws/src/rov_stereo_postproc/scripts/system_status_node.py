#!/usr/bin/env python3
"""System status aggregator — publishes SystemStatus at 1 Hz."""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rov_stereo_interfaces.msg import SystemStatus
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry


class SystemStatusNode(Node):
    def __init__(self):
        super().__init__('system_status_node')

        self.declare_parameter('imu_mode', 'disabled')
        self.imu_mode = self.get_parameter('imu_mode').get_parameter_value().string_value

        self.status_pub = self.create_publisher(
            SystemStatus, '/rov/stereo/status', 10)

        # Track state from subscriptions
        self.state = 'idle'
        self.map_point_count = 0
        self.last_odom_time = None
        self.last_export_path = ''
        self.fps_counter = 0
        self.current_fps = 0.0

        # Best-effort QoS to match publishers
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        # Subscribe to key topics to monitor state
        self.create_subscription(
            PointCloud2, '/rov/stereo/rtabmap/cloud_map',
            self.cloud_callback, 10)
        self.create_subscription(
            Odometry, '/rov/stereo/rtabmap/odom',
            self.odom_callback, sensor_qos)

        # Publish status at 1 Hz
        self.create_timer(1.0, self.publish_status)

        # FPS measurement timer
        self.create_timer(1.0, self.compute_fps)

        self.get_logger().info(f'System status node started (imu_mode={self.imu_mode})')

    def cloud_callback(self, msg):
        self.map_point_count = msg.width * msg.height
        self.state = 'scanning'

    def odom_callback(self, msg):
        self.last_odom_time = self.get_clock().now()
        self.fps_counter += 1
        self.state = 'scanning'

    def compute_fps(self):
        self.current_fps = float(self.fps_counter)
        self.fps_counter = 0

    def publish_status(self):
        msg = SystemStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.fps = self.current_fps
        msg.map_point_count = self.map_point_count
        msg.imu_active = self.imu_mode == 'enabled'
        msg.imu_mode = self.imu_mode
        msg.last_export_path = self.last_export_path
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SystemStatusNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
