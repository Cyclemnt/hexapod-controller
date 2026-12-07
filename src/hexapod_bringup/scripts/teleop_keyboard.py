#!/usr/bin/env python3
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


HELP_MSG = """
===================================================
      HEXAPOD TELEOP KEYBOARD (Omnidirectional)
===================================================
Movement (ZQSD / Arrow keys):
   z / Up Arrow    : Move forward (+X)
   s / Down Arrow  : Move backward (-X)
   a               : Strafe left (+Y)
   e               : Strafe right (-Y)
   q / Left Arrow  : Turn left (+Yaw)
   d / Right Arrow : Turn right (-Yaw)

Speed:
   + / = : Increase speed (+10%)
   -     : Decrease speed (-10%)

Posture:
   1 : Stand (/hexapod/stand)
   2 : Sit   (/hexapod/sit)

   Space / x : Emergency stop (0, 0, 0)
   Ctrl-C    : Quit
===================================================
"""


class HexapodTeleopKeyboard(Node):

    def __init__(self):
        super().__init__('hexapod_teleop_keyboard')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stand_cli = self.create_client(Trigger, '/hexapod/stand')
        self.sit_cli = self.create_client(Trigger, '/hexapod/sit')

        self.linear_speed = 0.08   # m/s
        self.angular_speed = 0.30  # rad/s
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        # Publish continuously at 20 Hz while moving so the 0.5s watchdog stays active
        self.timer = self.create_timer(0.05, self.publish_cmd)

    def publish_cmd(self):
        if self.vx != 0.0 or self.vy != 0.0 or self.wz != 0.0:
            msg = Twist()
            msg.linear.x = self.vx
            msg.linear.y = self.vy
            msg.angular.z = self.wz
            self.cmd_pub.publish(msg)

    def send_stop(self):
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.cmd_pub.publish(Twist())

    def call_trigger(self, client, label):
        if not client.wait_for_service(timeout_sec=0.5):
            print(f'\r[WARN] Service {label} unavailable.             ')
            return
        client.call_async(Trigger.Request())
        print(f'\r[INFO] Command sent: {label}                    ')


def get_key(settings, timeout=0.05):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    key = ''
    if rlist:
        key = sys.stdin.read(1)
        if key == '\x1b':
            r2, _, _ = select.select([sys.stdin], [], [], 0.01)
            if r2:
                key += sys.stdin.read(2)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = HexapodTeleopKeyboard()

    print(HELP_MSG)
    print(f'Current speed -> linear: {node.linear_speed:.3f} m/s | '
          f'angular: {node.angular_speed:.2f} rad/s')

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = get_key(settings, timeout=0.05)

            if key in ('z', 'Z', '\x1b[A'):
                node.vx, node.vy, node.wz = node.linear_speed, 0.0, 0.0
            elif key in ('s', 'S', '\x1b[B'):
                node.vx, node.vy, node.wz = -node.linear_speed, 0.0, 0.0
            elif key in ('a', 'A'):
                node.vx, node.vy, node.wz = 0.0, node.linear_speed, 0.0
            elif key in ('e', 'E'):
                node.vx, node.vy, node.wz = 0.0, -node.linear_speed, 0.0
            elif key in ('q', 'Q', '\x1b[D'):
                node.vx, node.vy, node.wz = 0.0, 0.0, node.angular_speed
            elif key in ('d', 'D', '\x1b[C'):
                node.vx, node.vy, node.wz = 0.0, 0.0, -node.angular_speed
            elif key in (' ', 'x', 'X'):
                node.send_stop()
            elif key in ('+', '='):
                node.linear_speed = min(0.25, node.linear_speed * 1.1)
                node.angular_speed = min(1.00, node.angular_speed * 1.1)
                print(f'\rSpeed -> lin: {node.linear_speed:.3f} m/s | '
                      f'ang: {node.angular_speed:.2f} rad/s     ')
            elif key == '-':
                node.linear_speed = max(0.01, node.linear_speed * 0.9)
                node.angular_speed = max(0.05, node.angular_speed * 0.9)
                print(f'\rSpeed -> lin: {node.linear_speed:.3f} m/s | '
                      f'ang: {node.angular_speed:.2f} rad/s     ')
            elif key == '1':
                node.send_stop()
                node.call_trigger(node.stand_cli, '/hexapod/stand')
            elif key == '2':
                node.send_stop()
                node.call_trigger(node.sit_cli, '/hexapod/sit')
            elif key == '\x03':  # Ctrl-C
                break
    finally:
        node.send_stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
