#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from pynput import keyboard
from std_msgs.msg import String

HELP = """
WASD manual controller -> /cmd_vel_manual (TwistStamped)
W/S: forward/back
A/D: arc left/right
Q/E: spin left/right
X: stop
C: cruise toggle (keeps last forward command)
ESC: quit
"""

class Wasd(Node):
    def __init__(self):
        super().__init__('wasd_controller')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel_manual', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)
        self.current_mode = 'MANUAL'

        self.linear = 0.20
        self.angular = 1.00

        self.keys = {k: False for k in ['w','a','s','d','q','e']}
        self.lock = threading.Lock()
        self.cruise = False
        self.cruise_lx = 0.0
        self.cruise_az = 0.0

        self.timer = self.create_timer(0.05, self.tick)
        print(HELP)

    def msg(self, lx, az):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(lx)
        m.twist.angular.z = float(az)
        return m

    def stop(self):
        self.cruise = False
        self.pub.publish(self.msg(0.0, 0.0))

    def tick(self):
        with self.lock:
            st = dict(self.keys)
            cruise = self.cruise
            clx, caz = self.cruise_lx, self.cruise_az

        if cruise:
            self.pub.publish(self.msg(clx, caz))
            return

        lx = 0.0; az = 0.0
        if st['w'] and not st['s']:
            lx = self.linear
        elif st['s'] and not st['w']:
            lx = -self.linear

        if st['q'] and not st['e']:
            lx = 0.0; az = self.angular
        elif st['e'] and not st['q']:
            lx = 0.0; az = -self.angular
        else:
            if st['a'] and not st['d']:
                az = self.angular * 0.7
            elif st['d'] and not st['a']:
                az = -self.angular * 0.7

        self.pub.publish(self.msg(lx, az))

def main():
    rclpy.init()
    node = Wasd()

    def on_press(key):
        try:
            k = key.char.lower()
        except Exception:
            k = None

        if key == keyboard.Key.esc:
            return False

        with node.lock:
            if k in node.keys:
                node.keys[k] = True

        if k == 'x':
            node.stop()

        if k == 'c':
            # toggle cruise: keeps current forward motion only
            with node.lock:
                node.cruise = not node.cruise
                if node.cruise:
                    # set cruise to forward
                    node.cruise_lx = max(node.linear, 0.05)
                    node.cruise_az = 0.0
            print(f"Cruise: {'ON' if node.cruise else 'OFF'}")

        if k == 'm':
            if node.current_mode == 'MANUAL':
                node.current_mode = 'AUTO'
            else:
                node.current_mode = 'MANUAL'

            msg = String()
            msg.data = node.current_mode
            node.mode_pub.publish(msg)

            print(f"\nMODE SWITCHED TO: {node.current_mode}\n")


    def on_release(key):
        try:
            k = key.char.lower()
        except Exception:
            k = None
        with node.lock:
            if k in node.keys:
                node.keys[k] = False

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
