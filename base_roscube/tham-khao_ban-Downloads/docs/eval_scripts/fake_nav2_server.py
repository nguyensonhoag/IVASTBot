#!/usr/bin/env python3
"""Dummy NavigateToPose action server — evaluate LLM nav-intent WITHOUT Nav2.

Why this exists
---------------
guide_node gates EVERY guide request on the real Nav2 action server: if nothing
answers /navigate_to_pose it bails out *before* publishing the target room
(guide_node.py:135-150), so /conversation/guide/state never carries room_name.
That makes nav-intent unmeasurable when Nav2 is off.

This stand-in advertises the same action so guide_node's gate passes, then
reports SUCCEEDED immediately. No real base is launched, so the robot never
moves — but guide_node now publishes GuideState(NAVIGATING, room_name), i.e.
the room the LLM picked lands in the rosbag. That room_name maps 1:1 to a saved
waypoint, which is exactly the nav-intent we want to score.

Usage (own terminal, after sourcing the workspace):
    PYTHONNOUSERSITE=1 python3 src/docs/eval_scripts/fake_nav2_server.py
Then launch the conversation pipeline as usual and record Bag B. SAFE: never
run this against a real robot — it would ACK Nav2 goals that do nothing.
"""

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose


class FakeNav2Server(Node):
    def __init__(self):
        super().__init__('fake_nav2_server')
        self._srv = ActionServer(
            self, NavigateToPose, '/navigate_to_pose', self._execute,
        )
        self.get_logger().info(
            'Fake /navigate_to_pose up — accepts goals and reports SUCCEEDED '
            'immediately (NO motion). For conversation nav-intent eval only.'
        )

    def _execute(self, goal_handle):
        p = goal_handle.request.pose.pose.position
        self.get_logger().info(
            f'Goal x={p.x:.2f} y={p.y:.2f} -> SUCCEEDED (fake, no motion)'
        )
        goal_handle.succeed()
        return NavigateToPose.Result()


def main():
    rclpy.init()
    node = FakeNav2Server()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
