#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan


class SafetyGuard(Node):
    """
    Safety / watchdog node.
    - Input commands:  /cmd_vel_in  (TwistStamped)
    - Output commands: /cmd_vel     (TwistStamped)
    - Sensor:          /scan
    """

    def __init__(self):
        super().__init__('safety_guard')

        # Parameters
        self.declare_parameter('front_angle_deg', 25.0)
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('cmd_timeout', 0.25)

        self.front_angle = math.radians(
            float(self.get_parameter('front_angle_deg').value)
        )
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        self.last_cmd = None
        self.last_cmd_time = 0.0
        self.min_front = float('inf')

        # ROS interfaces
        self.cmd_sub = self.create_subscription(
            TwistStamped, '/cmd_vel_in', self.cmd_cb, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, 10
        )
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/cmd_vel', 10
        )

        self.timer = self.create_timer(0.05, self.loop)  # 20 Hz

        self.get_logger().info(
            "SafetyGuard started. Listening on /cmd_vel_in, publishing to /cmd_vel."
        )

    def cmd_cb(self, msg: TwistStamped):
        self.last_cmd = msg
        self.last_cmd_time = time.time()

    def scan_cb(self, scan: LaserScan):
        min_r = float('inf')
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                if r < min_r:
                    min_r = r
        self.min_front = min_r


    def loop(self):
        now = time.time()

        # No recent command -> STOP
        if self.last_cmd is None or (now - self.last_cmd_time) > self.cmd_timeout:
            self.publish_stop()
            return

        desired = self.last_cmd

        # Obstacle in front -> stop forward motion
        if self.min_front < self.stop_distance and desired.twist.linear.x > 0.0:
            safe = TwistStamped()
            safe.header.stamp = self.get_clock().now().to_msg()
            safe.header.frame_id = 'base_link'
            safe.twist.angular.z = desired.twist.angular.z
            self.cmd_pub.publish(safe)
            return

        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.twist = desired.twist
        self.cmd_pub.publish(out)

    def publish_stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = 0.0
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = SafetyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
