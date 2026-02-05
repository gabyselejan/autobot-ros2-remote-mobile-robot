#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

def finite(r):
    return r is not None and math.isfinite(r)

class WallFollowerRight(Node):
    def __init__(self):
        super().__init__('wall_follower_right')

        # Tunables (safe defaults for VM)
        self.declare_parameter('target_right', 0.35)     # desired wall distance (m)
        self.declare_parameter('front_stop', 0.55)       # if obstacle closer than this in front -> turn
        self.declare_parameter('forward_speed', 0.08)    # m/s
        self.declare_parameter('kp', 1.6)                # steering gain
        self.declare_parameter('max_turn', 1.2)          # rad/s clamp
        self.declare_parameter('right_angle_deg', -90.0) # right direction angle (deg)

        self.target_right = float(self.get_parameter('target_right').value)
        self.front_stop = float(self.get_parameter('front_stop').value)
        self.forward_speed = float(self.get_parameter('forward_speed').value)
        self.kp = float(self.get_parameter('kp').value)
        self.max_turn = float(self.get_parameter('max_turn').value)
        self.right_angle = math.radians(float(self.get_parameter('right_angle_deg').value))

        self.scan = None
        self.sub = self.create_subscription(LaserScan, '/scan', self.cb_scan, 10)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel_auto', 10)
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz

        self.get_logger().info("WallFollowerRight started. Publishing /cmd_vel_auto")

    def cb_scan(self, msg: LaserScan):
        self.scan = msg

    def range_at_angle(self, scan: LaserScan, angle_rad: float):
        # Find closest index for desired angle
        if scan is None:
            return float('inf')

        if scan.angle_increment == 0.0:
            return float('inf')

        idx = int(round((angle_rad - scan.angle_min) / scan.angle_increment))
        idx = max(0, min(idx, len(scan.ranges) - 1))

        # take a small window for stability
        window = 3
        vals = []
        for j in range(max(0, idx - window), min(len(scan.ranges), idx + window + 1)):
            r = scan.ranges[j]
            if finite(r) and scan.range_min < r < scan.range_max:
                vals.append(r)
        return min(vals) if vals else float('inf')

    def min_front(self, scan: LaserScan, front_deg=30.0):
        # minimum distance in a front cone [-front_deg, +front_deg]
        if scan is None:
            return float('inf')

        cone = math.radians(front_deg)
        angle = scan.angle_min
        m = float('inf')
        for r in scan.ranges:
            if -cone <= angle <= cone:
                if finite(r) and scan.range_min < r < scan.range_max:
                    m = min(m, r)
            angle += scan.angle_increment
        return m

    def msg(self, lx, az):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.twist.linear.x = float(lx)
        t.twist.angular.z = float(az)
        return t

    def tick(self):
        if self.scan is None:
            self.pub.publish(self.msg(0.0, 0.0))
            return

        front = self.min_front(self.scan, front_deg=30.0)
        right = self.range_at_angle(self.scan, self.right_angle)

        # If something is close in front -> turn left in place
        if front < self.front_stop:
            self.pub.publish(self.msg(0.0, +self.max_turn))
            return

        # If no wall detected on right (inf) -> gently turn right to search
        if not math.isfinite(right) or right == float('inf'):
            self.pub.publish(self.msg(self.forward_speed * 0.6, -0.4))
            return

        # Wall following: keep right distance
        error = self.target_right - right  # positive -> too far? actually: if right is big, error negative -> steer right
        az = -self.kp * error              # sign chosen for right wall
        az = max(-self.max_turn, min(self.max_turn, az))

        self.pub.publish(self.msg(self.forward_speed, az))

def main():
    rclpy.init()
    node = WallFollowerRight()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(node.msg(0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
