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
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.cmd_pub.publish(Twist())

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
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''

    first = os.read(fd, 1)
    if not first:
        return None

    b0 = first[0]
    if b0 >= 0xC0:
        # Read continuation bytes of multi-byte UTF-8 character so it is not split or ignored
        expected_len = 4 if b0 >= 0xF0 else (3 if b0 >= 0xE0 else 2)
        buf = bytearray(first)
        for _ in range(expected_len - 1):
            r_utf, _, _ = select.select([fd], [], [], 0.01)
            if not r_utf:
                break
            nxt = os.read(fd, 1)
            if not nxt:
                break
            buf.extend(nxt)
        return buf.decode('utf-8', errors='ignore')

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


def _prompt_estop_confirm(node):
    node.send_stop()
    print(
        f"\r[CONFIRM] Hardware E-Stop (/hexapod/estop, walking stopped): "
        f"disables torque on all 18 servos. Press 'y' within {CONFIRM_TIMEOUT_SEC:.0f}s "
        f"to confirm, any other key to cancel.",
        end='\r\n',
        flush=True,
    )
    return 'estop', time.monotonic() + CONFIRM_TIMEOUT_SEC


def _prompt_reset_confirm(node):
    node.send_stop()
    print(
        f"\r[CONFIRM] Reset safety / restart (/hexapod/reset_safety, walking stopped): "
        f"re-enables torque at current servo positions. Press 'y' within {CONFIRM_TIMEOUT_SEC:.0f}s "
        f"to confirm, any other key to cancel.",
        end='\r\n',
        flush=True,
    )
    return 'reset_safety', time.monotonic() + CONFIRM_TIMEOUT_SEC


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
                        pending_action, pending_action_deadline = _prompt_estop_confirm(node)
                continue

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
                old_lin, old_ang = node.linear_speed, node.angular_speed
                node.linear_speed = min(0.25, node.linear_speed * 1.1)
                node.angular_speed = min(1.00, node.angular_speed * 1.1)
                if node.vx != 0.0:
                    node.vx = node.linear_speed if node.vx > 0.0 else -node.linear_speed
                if node.vy != 0.0:
                    node.vy = node.linear_speed if node.vy > 0.0 else -node.linear_speed
                if node.wz != 0.0:
                    node.wz = node.angular_speed if node.wz > 0.0 else -node.angular_speed
                if node.linear_speed != old_lin or node.angular_speed != old_ang:
                    print(f'\r[INFO] Speed -> lin: {node.linear_speed:.3f} m/s | '
                          f'ang: {node.angular_speed:.2f} rad/s',
                          end='\r\n', flush=True)
            elif key == '-':
                old_lin, old_ang = node.linear_speed, node.angular_speed
                node.linear_speed = max(0.01, node.linear_speed * 0.9)
                node.angular_speed = max(0.05, node.angular_speed * 0.9)
                if node.vx != 0.0:
                    node.vx = node.linear_speed if node.vx > 0.0 else -node.linear_speed
                if node.vy != 0.0:
                    node.vy = node.linear_speed if node.vy > 0.0 else -node.linear_speed
                if node.wz != 0.0:
                    node.wz = node.angular_speed if node.wz > 0.0 else -node.angular_speed
                if node.linear_speed != old_lin or node.angular_speed != old_ang:
                    print(f'\r[INFO] Speed -> lin: {node.linear_speed:.3f} m/s | '
                          f'ang: {node.angular_speed:.2f} rad/s',
                          end='\r\n', flush=True)
            elif key == '1':
                node.send_stop()
                node.call_trigger(node.stand_cli, '/hexapod/stand')
            elif key == '2':
                node.send_stop()
                node.call_trigger(node.sit_cli, '/hexapod/sit')
            elif key in ('k', 'K'):
                pending_action, pending_action_deadline = _prompt_estop_confirm(node)
            elif key in ('r', 'R'):
                pending_action, pending_action_deadline = _prompt_reset_confirm(node)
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
