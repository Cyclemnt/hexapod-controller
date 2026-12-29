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


CONFIRM_TIMEOUT_SEC = 5.0
MOVEMENT_KEYS = {
    'z': (1, 0, 0), 's': (-1, 0, 0),
    'a': (0, 1, 0), 'e': (0, -1, 0),
    'q': (0, 0, 1), 'd': (0, 0, -1),
    '\x1b[A': (1, 0, 0), '\x1b[B': (-1, 0, 0),
    '\x1b[D': (0, 0, 1), '\x1b[C': (0, 0, -1),
}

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

Stop / Safety:
   Space / x : Stop walking (Twist 0, 0, 0 on /cmd_vel)
   k         : Hardware E-Stop (/hexapod/estop, confirm with 'y')
   r         : Reset safety / restart (/hexapod/reset_safety, confirm with 'y')
   Ctrl-C    : Quit
===================================================
"""


class HexapodTeleopKeyboard(Node):

    def __init__(self):
        super().__init__('hexapod_teleop_keyboard')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stand_cli = self.create_client(Trigger, '/hexapod/stand')
        self.sit_cli = self.create_client(Trigger, '/hexapod/sit')
        self.estop_cli = self.create_client(Trigger, '/hexapod/estop')
        self.reset_safety_cli = self.create_client(Trigger, '/hexapod/reset_safety')

        self.linear_speed = 0.08   # m/s
        self.angular_speed = 0.30  # rad/s
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self._pending_trigger_future = None
        self._pending_trigger_label = None
        self._pending_trigger_time = 0.0
        self._trigger_timeout_sec = 2.0
        self._estop_futures = set()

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
        self.vx = self.vy = self.wz = 0.0
        self.cmd_pub.publish(Twist())

    def adjust_speed(self, factor):
        old_speeds = (self.linear_speed, self.angular_speed)
        self.linear_speed = min(0.25, max(0.01, self.linear_speed * factor))
        self.angular_speed = min(1.00, max(0.05, self.angular_speed * factor))

        if self.vx:
            self.vx = self.linear_speed if self.vx > 0 else -self.linear_speed
        if self.vy:
            self.vy = self.linear_speed if self.vy > 0 else -self.linear_speed
        if self.wz:
            self.wz = self.angular_speed if self.wz > 0 else -self.angular_speed

        if old_speeds != (self.linear_speed, self.angular_speed):
            print(f'\r[INFO] Speed -> lin: {self.linear_speed:.3f} m/s | '
                  f'ang: {self.angular_speed:.2f} rad/s', end='\r\n', flush=True)

    def _on_trigger_response(self, future, label):
        self._estop_futures.discard(future)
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

    def call_trigger(self, client, label, bypass_pending=False):
        if not bypass_pending and self._pending_trigger_future is not None:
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

        if not client.service_is_ready():
            print(f'\r[WARN] Service {label} unavailable.', end='\r\n', flush=True)
            return

        future = client.call_async(Trigger.Request())
        if bypass_pending:
            self._estop_futures.add(future)
        else:
            self._pending_trigger_future = future
            self._pending_trigger_label = label
            self._pending_trigger_time = time.monotonic()
        future.add_done_callback(
            lambda fut, srv_label=label: self._on_trigger_response(fut, srv_label)
        )
        print(f'\r[INFO] Command sent: {label}', end='\r\n', flush=True)


def get_key(fd, timeout=0.02):
    """Read one key, keeping ANSI arrow-key sequences together."""
    ready, _, _ = select.select([fd], [], [], timeout)
    if not ready:
        return ''

    first = os.read(fd, 1)
    if not first:
        return None
    if first != b'\x1b':
        return first.decode('utf-8', errors='ignore')

    sequence = bytearray(first)
    while len(sequence) < 6:
        ready, _, _ = select.select([fd], [], [], 0.005)
        if not ready:
            break
        char = os.read(fd, 1)
        if not char:
            break
        sequence.extend(char)
        # ANSI CSI/SS3 sequences end with a byte in the range 0x40..0x7e.
        if len(sequence) >= 3 and 0x40 <= char[0] <= 0x7E:
            break
    return sequence.decode('utf-8', errors='ignore')


def _prompt_safety_confirmation(node, action):
    node.send_stop()
    if action == 'estop':
        label = 'Hardware E-Stop (/hexapod/estop): torque will be disabled on all 18 servos.'
    else:
        label = 'Reset safety (/hexapod/reset_safety): torque will be re-enabled at current positions.'
    print(f'\r[CONFIRM] {label} Press y within {CONFIRM_TIMEOUT_SEC:.0f}s to confirm; any other key cancels.',
          end='\r\n', flush=True)
    return action, time.monotonic() + CONFIRM_TIMEOUT_SEC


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

        pending_action = None
        pending_action_deadline = 0.0

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)

            if pending_action is not None and time.monotonic() >= pending_action_deadline:
                label = '/hexapod/estop' if pending_action == 'estop' else '/hexapod/reset_safety'
                print(
                    f'\r[INFO] Confirmation timed out; {label} cancelled.',
                    end='\r\n',
                    flush=True,
                )
                pending_action = None
                pending_action_deadline = 0.0

            key = get_key(fd, timeout=0.02)
            if key is None:
                break
            if key == '':
                continue
            if key == '\x03':  # Ctrl-C
                break

            if pending_action is not None:
                if ((pending_action == 'estop' and key in ('k', 'K')) or
                        (pending_action == 'reset_safety' and key in ('r', 'R'))):
                    continue
                if key in ('y', 'Y'):
                    action = pending_action
                    pending_action = None
                    pending_action_deadline = 0.0
                    node.send_stop()
                    if action == 'estop':
                        node.call_trigger(node.estop_cli, '/hexapod/estop', bypass_pending=True)
                    else:
                        node.call_trigger(node.reset_safety_cli, '/hexapod/reset_safety')
                else:
                    action = pending_action
                    label = '/hexapod/estop' if action == 'estop' else '/hexapod/reset_safety'
                    pending_action = None
                    pending_action_deadline = 0.0
                    print(f'\r[INFO] {label} cancelled.', end='\r\n', flush=True)
                    if key in (' ', 'x', 'X'):
                        node.send_stop()
                    elif action == 'reset_safety' and key in ('k', 'K'):
                        pending_action, pending_action_deadline = _prompt_safety_confirmation(node, 'estop')
                continue

            movement = MOVEMENT_KEYS.get(key if key.startswith('\x1b') else key.lower())
            if movement is not None:
                node.vx = movement[0] * node.linear_speed
                node.vy = movement[1] * node.linear_speed
                node.wz = movement[2] * node.angular_speed
            elif key in (' ', 'x', 'X'):
                node.send_stop()
            elif key in ('+', '='):
                node.adjust_speed(1.1)
            elif key == '-':
                node.adjust_speed(0.9)
            elif key == '1':
                node.send_stop()
                node.call_trigger(node.stand_cli, '/hexapod/stand')
            elif key == '2':
                node.send_stop()
                node.call_trigger(node.sit_cli, '/hexapod/sit')
            elif key in ('k', 'K'):
                pending_action, pending_action_deadline = _prompt_safety_confirmation(node, 'estop')
            elif key in ('r', 'R'):
                pending_action, pending_action_deadline = _prompt_safety_confirmation(node, 'reset_safety')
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
