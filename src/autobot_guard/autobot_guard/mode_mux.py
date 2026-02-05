#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

class ModeMux(Node):
    def __init__(self):
        super().__init__('mode_mux')

        self.declare_parameter('mode', 'MANUAL')     # MANUAL / AUTO
        self.declare_parameter('cmd_timeout', 0.5)

        self.mode = str(self.get_parameter('mode').value).upper()
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        self.last_manual = None
        self.last_auto = None
        self.t_manual = 0.0
        self.t_auto = 0.0

        self.sub_mode = self.create_subscription(String, '/mode', self.cb_mode, 10)
        self.sub_manual = self.create_subscription(TwistStamped, '/cmd_vel_manual', self.cb_manual, 10)
        self.sub_auto = self.create_subscription(TwistStamped, '/cmd_vel_auto', self.cb_auto, 10)

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel_in', 10)
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz

        self.get_logger().info(f"ModeMux started. Mode={self.mode}. Publishing /cmd_vel_in")

    def cb_mode(self, msg: String):
        m = msg.data.strip().upper()
        if m in ['MANUAL', 'AUTO']:
            self.mode = m
            self.get_logger().info(f"Mode set to {self.mode}")

    def cb_manual(self, msg: TwistStamped):
        self.last_manual = msg
        self.t_manual = time.time()

    def cb_auto(self, msg: TwistStamped):
        self.last_auto = msg
        self.t_auto = time.time()

    def stop_msg(self):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        return m

    def tick(self):
        now = time.time()

        if self.mode == 'AUTO':
            if self.last_auto is None or (now - self.t_auto) > self.cmd_timeout:
                self.pub.publish(self.stop_msg())
                return
            out = self.last_auto
        else:
            if self.last_manual is None or (now - self.t_manual) > self.cmd_timeout:
                self.pub.publish(self.stop_msg())
                return
            out = self.last_manual

        # refresh stamp
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = out.header.frame_id if out.header.frame_id else 'base_link'
        msg.twist = out.twist
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = ModeMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(node.stop_msg())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
