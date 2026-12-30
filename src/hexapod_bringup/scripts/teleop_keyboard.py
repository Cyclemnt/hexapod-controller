#!/usr/bin/env python3
"""Keyboard teleoperation: velocity on /cmd_vel, posture and safety services."""
import os
import re
import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


HELP = """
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
   Space / x : Stop walking
   k         : Hardware E-Stop (confirm with 'y')
   r         : Reset safety / restart (confirm with 'y')
   Ctrl-C    : Quit
===================================================
"""

# (forward, left, turn)
MOVES = {
    'z': (1, 0, 0), 's': (-1, 0, 0), 'a': (0, 1, 0), 'e': (0, -1, 0),
    'q': (0, 0, 1), 'd': (0, 0, -1),
    '\x1b[A': (1, 0, 0), '\x1b[B': (-1, 0, 0), '\x1b[D': (0, 0, 1), '\x1b[C': (0, 0, -1),
}
SAFETY = {  # key: (service, warning shown before confirmation)
    'k': ('estop', 'torque will be disabled on all 18 servos.'),
    'r': ('reset_safety', 'torque will be re-enabled, then the robot resumes its commanded posture.'),
}
CONFIRM_TIMEOUT_SEC = 5.0
SERVICE_TIMEOUT_SEC = 2.0


def say(text):
    print(f'\r{text}', end='\r\n', flush=True)  # the terminal is in raw mode


class Teleop(Node):

    def __init__(self):
        super().__init__('hexapod_teleop_keyboard')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.services_ = {name: self.create_client(Trigger, f'/hexapod/{name}')
                          for name in ('stand', 'sit', 'estop', 'reset_safety')}
        self.linear = 0.08   # m/s
        self.angular = 0.30  # rad/s
        self.direction = (0, 0, 0)
        self.pending = None  # (future, name, start time) of the request in flight
        # Repeated while moving: the locomotion node stops after cmd_vel_timeout_sec of silence.
        self.create_timer(0.05, lambda: any(self.direction) and self.publish())

    def publish(self):
        msg = Twist()
        msg.linear.x = self.direction[0] * self.linear
        msg.linear.y = self.direction[1] * self.linear
        msg.angular.z = self.direction[2] * self.angular
        self.publisher.publish(msg)

    def move(self, direction):
        self.direction = direction
        self.publish()

    def stop(self):
        self.move((0, 0, 0))

    def scale_speed(self, factor):
        self.linear = min(0.25, max(0.01, self.linear * factor))
        self.angular = min(1.00, max(0.05, self.angular * factor))
        say(f'[INFO] Speed -> lin: {self.linear:.3f} m/s | ang: {self.angular:.2f} rad/s')

    def call(self, name):
        """Call /hexapod/<name>, one request at a time except for the E-stop."""
        urgent = name == 'estop'
        if not urgent and self.pending:
            future, previous, start = self.pending
            if not future.done() and time.monotonic() - start < SERVICE_TIMEOUT_SEC:
                say(f'[WARN] {previous} still in flight, ignoring {name}.')
                return
        client = self.services_[name]
        if not client.service_is_ready():
            say(f'[WARN] Service {name} unavailable.')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda done: self.report(name, done))
        if not urgent:
            self.pending = (future, name, time.monotonic())
        say(f'[INFO] Command sent: {name}')

    def report(self, name, future):
        if future.exception() or future.result() is None:
            say(f'[ERROR] Service {name} failed: {future.exception()}')
            return
        response = future.result()
        say(f'[{"INFO" if response.success else "WARN"}] {name}: {response.message}')


def read_keys(fd):
    """Return the keys typed (escape sequences kept whole), or None at end of input."""
    if not select.select([fd], [], [], 0.02)[0]:
        return []
    data = os.read(fd, 64)
    if not data:
        return None
    # Wait a little for the rest of an escape sequence cut in two.
    while re.search(rb'\x1b([\[O][0-9;]*)?$', data) and select.select([fd], [], [], 0.005)[0]:
        data += os.read(fd, 64)
    return re.findall(r'\x1b[\[O][0-9;]*[@-~]|.', data.decode('utf-8', errors='ignore'), re.S)


def run(node, fd):
    confirm = None  # (key, deadline) of the safety action awaiting 'y'
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.0)
        if confirm and time.monotonic() >= confirm[1]:
            say(f'[INFO] Confirmation timed out, {SAFETY[confirm[0]][0]} cancelled.')
            confirm = None

        keys = read_keys(fd)
        if keys is None:
            return
        for raw in keys:
            key = raw if raw.startswith('\x1b') else raw.lower()
            if key == '\x03':  # Ctrl-C
                return
            if confirm:
                pending = confirm[0]
                if key == pending:  # key auto-repeat
                    continue
                confirm = None
                if key == 'y':
                    node.stop()
                    node.call(SAFETY[pending][0])
                    continue
                say(f'[INFO] {SAFETY[pending][0]} cancelled.')
                # Only stop, or escalate from reset to E-stop; other keys just cancel.
                if not (key in (' ', 'x') or (pending == 'r' and key == 'k')):
                    continue

            if key in MOVES:
                node.move(MOVES[key])
            elif key in (' ', 'x'):
                node.stop()
            elif key in ('+', '='):
                node.scale_speed(1.1)
            elif key == '-':
                node.scale_speed(0.9)
            elif key in ('1', '2'):
                node.stop()
                node.call('stand' if key == '1' else 'sit')
            elif key in SAFETY:
                node.stop()
                confirm = (key, time.monotonic() + CONFIRM_TIMEOUT_SEC)
                say(f'[CONFIRM] {SAFETY[key][0]}: {SAFETY[key][1]} '
                    f'Press y within {CONFIRM_TIMEOUT_SEC:.0f}s, any other key cancels.')


def main():
    if not sys.stdin.isatty():
        sys.exit('[ERROR] teleop_keyboard requires an interactive TTY on stdin.')
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    rclpy.init()
    node = Teleop()
    print(HELP)
    print(f'Current speed -> linear: {node.linear:.3f} m/s | angular: {node.angular:.2f} rad/s', flush=True)
    try:
        tty.setraw(fd)
        run(node, fd)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        if rclpy.ok():
            node.stop()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
