#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

class AutoPilot(Node):
    def __init__(self):
        super().__init__('autopilot')

        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('front_angle_deg', 25.0)
        self.declare_parameter('forward_speed', 0.15)
        self.declare_parameter('turn_speed', 1.0)

        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.front_angle = math.radians(float(self.get_parameter('front_angle_deg').value))
        self.forward_speed = float(self.get_parameter('forward_speed').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)

        self.min_front = float('inf')

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.cb_scan, 10)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel_auto', 10)
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz

        self.get_logger().info("AutoPilot started. Publishing /cmd_vel_auto")

    def cb_scan(self, scan: LaserScan):
        min_r = float('inf')
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                min_r = min(min_r, r)
        self.min_front = min_r


    def make(self, lx, az):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(lx)
        m.twist.angular.z = float(az)
        return m

    def tick(self):
        # simple behavior: go forward if free, else spin left
        if self.min_front < self.stop_distance:
            self.pub.publish(self.make(0.0, self.turn_speed))
        else:
            self.pub.publish(self.make(self.forward_speed, 0.0))

def main():
    rclpy.init()
    node = AutoPilot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(node.make(0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
