#!/usr/bin/env python3
import os
import select
import sys
import termios
import time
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

        self._pending_trigger_future = None
        self._pending_trigger_label = None
        self._pending_trigger_time = 0.0
        self._trigger_timeout_sec = 2.0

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

    def _on_trigger_response(self, future, label):
        if future is self._pending_trigger_future:
            self._pending_trigger_future = None
            self._pending_trigger_label = None
            self._pending_trigger_time = 0.0

        try:
            response = future.result()
        except Exception as exc:
            print(f'\r[ERROR] Service {label} failed: {exc}', end='\r\n', flush=True)
            return

        if response is None:
            print(f'\r[ERROR] Service {label} returned no response.', end='\r\n', flush=True)
        elif response.success:
            print(f'\r[INFO] {label}: {response.message}', end='\r\n', flush=True)
        else:
            print(f'\r[WARN] {label} rejected: {response.message}', end='\r\n', flush=True)

    def call_trigger(self, client, label):
        if self._pending_trigger_future is not None:
            if not self._pending_trigger_future.done():
                elapsed = time.monotonic() - self._pending_trigger_time
                if elapsed < self._trigger_timeout_sec:
                    print(
                        f'\r[WARN] Request {self._pending_trigger_label} still in flight; ignoring {label}.',
                        end='\r\n',
                        flush=True,
                    )
                    return
                print(
                    f'\r[WARN] Previous request {self._pending_trigger_label} timed out after '
                    f'{self._trigger_timeout_sec:.1f}s; clearing pending state.',
                    end='\r\n',
                    flush=True,
                )
            self._pending_trigger_future = None
            self._pending_trigger_label = None
            self._pending_trigger_time = 0.0

        if not client.wait_for_service(timeout_sec=0.5):
            print(f'\r[WARN] Service {label} unavailable.', end='\r\n', flush=True)
            return

        future = client.call_async(Trigger.Request())
        self._pending_trigger_future = future
        self._pending_trigger_label = label
        self._pending_trigger_time = time.monotonic()
        future.add_done_callback(
            lambda fut, srv_label=label: self._on_trigger_response(fut, srv_label)
        )
        print(f'\r[INFO] Command sent: {label}', end='\r\n', flush=True)


def get_key(fd, timeout=0.02):
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''

    first = os.read(fd, 1)
    if not first:
        return None

    key = first.decode('utf-8', errors='ignore')
    if key == '\x1b':
        r2, _, _ = select.select([fd], [], [], 0.01)
        if r2:
            second = os.read(fd, 1)
            if second:
                key += second.decode('utf-8', errors='ignore')
                # Consume full CSI/SS3 sequences (e.g. '\x1b[A', '\x1b[21~')
                # without blocking or leaving trailing digits ('1', '2').
                if second in (b'[', b'O'):
                    for _ in range(6):
                        r_next, _, _ = select.select([fd], [], [], 0.01)
                        if not r_next:
                            break
                        nxt = os.read(fd, 1)
                        if not nxt:
                            break
                        key += nxt.decode('utf-8', errors='ignore')
                        if 0x40 <= nxt[0] <= 0x7E:
                            break
    return key


def main():
    if not sys.stdin.isatty():
        print('[ERROR] teleop_keyboard requires an interactive TTY on stdin.',
              file=sys.stderr)
        sys.exit(1)

    fd = sys.stdin.fileno()
    try:
        settings = termios.tcgetattr(fd)
    except termios.error as exc:
        print(f'[ERROR] Unable to read terminal settings: {exc}', file=sys.stderr)
        sys.exit(1)

    node = None
    raw_mode = False
    try:
        rclpy.init()
        node = HexapodTeleopKeyboard()

        print(HELP_MSG)
        print(f'Current speed -> linear: {node.linear_speed:.3f} m/s | '
              f'angular: {node.angular_speed:.2f} rad/s', flush=True)

        raw_mode = True
        tty.setraw(fd)

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = get_key(fd, timeout=0.02)
            if key is None:
                break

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
                      f'ang: {node.angular_speed:.2f} rad/s     ',
                      end='\r\n', flush=True)
            elif key == '-':
                node.linear_speed = max(0.01, node.linear_speed * 0.9)
                node.angular_speed = max(0.05, node.angular_speed * 0.9)
                print(f'\rSpeed -> lin: {node.linear_speed:.3f} m/s | '
                      f'ang: {node.angular_speed:.2f} rad/s     ',
                      end='\r\n', flush=True)
            elif key == '1':
                node.send_stop()
                node.call_trigger(node.stand_cli, '/hexapod/stand')
            elif key == '2':
                node.send_stop()
                node.call_trigger(node.sit_cli, '/hexapod/sit')
            elif key == '\x03':  # Ctrl-C
                break
    finally:
        if raw_mode:
            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, settings)
            except termios.error:
                pass
        if rclpy.ok():
            if node is not None:
                try:
                    node.send_stop()
                except Exception:
                    pass
                node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
