#!/usr/bin/env python3
"""Simple keyboard teleop for diff-drive robots (/cmd_vel)."""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


MSG = """
Keyboard teleop (hold key to move; release to stop)
---------------------------
  w : forward          s : backward
  a : rotate left      d : rotate right

  1 : increase linear speed
  2 : increase angular speed
  3 : decrease linear speed
  4 : decrease angular speed

  space : stop
  Ctrl+C : quit
---------------------------
"""


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.5)
        self.declare_parameter('linear_step', 0.05)
        self.declare_parameter('angular_step', 0.1)
        self.declare_parameter('max_linear_speed', 1.0)
        self.declare_parameter('max_angular_speed', 2.0)

        topic = self.get_parameter('cmd_vel_topic').value
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.linear_step = float(self.get_parameter('linear_step').value)
        self.angular_step = float(self.get_parameter('angular_step').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)

        self.publisher_ = self.create_publisher(Twist, topic, 10)
        self.move_bindings = {
            'w': (1.0, 0.0),
            's': (-1.0, 0.0),
            'a': (0.0, 1.0),
            'd': (0.0, -1.0),
        }
        self.speed_bindings = {
            '1': ('linear', 1),
            '2': ('angular', 1),
            '3': ('linear', -1),
            '4': ('angular', -1),
        }

    def clamp_speeds(self):
        self.linear_speed = min(self.max_linear_speed, max(0.0, self.linear_speed))
        self.angular_speed = min(self.max_angular_speed, max(0.0, self.angular_speed))

    def print_status(self, linear_x, angular_z):
        sys.stdout.write(
            f'\rlinear {linear_x:+.2f} m/s  angular {angular_z:+.2f} rad/s  '
            f'[limits: lin={self.linear_speed:.2f} ang={self.angular_speed:.2f}]   '
        )
        sys.stdout.flush()

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        linear_x = 0.0
        angular_z = 0.0

        print(MSG)
        self.print_status(linear_x, angular_z)

        try:
            while rclpy.ok():
                key = get_key(settings)
                if key == '\x03':
                    break
                if key == ' ':
                    linear_x = 0.0
                    angular_z = 0.0
                elif key in self.move_bindings:
                    lx, az = self.move_bindings[key]
                    linear_x = lx * self.linear_speed
                    angular_z = az * self.angular_speed
                elif key in self.speed_bindings:
                    axis, direction = self.speed_bindings[key]
                    if axis == 'linear':
                        self.linear_speed += direction * self.linear_step
                    else:
                        self.angular_speed += direction * self.angular_step
                    self.clamp_speeds()
                elif key:
                    linear_x = 0.0
                    angular_z = 0.0
                else:
                    linear_x = 0.0
                    angular_z = 0.0

                twist = Twist()
                twist.linear.x = linear_x
                twist.angular.z = angular_z
                self.publisher_.publish(twist)
                self.print_status(linear_x, angular_z)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            self.publisher_.publish(Twist())
            print('\nStopped.')


def main():
    rclpy.init()
    node = KeyboardTeleop()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
