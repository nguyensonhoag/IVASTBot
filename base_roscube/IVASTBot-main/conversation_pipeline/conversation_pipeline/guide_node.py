"""Bridge node: turns conversational guide intents into Nav2 goals.

The node owns the NavigateToPose action client and a small FSM for the guide
flow:  IDLE → NAVIGATING → ARRIVED → (RETURNING) → IDLE.  It exposes two
services for session_node to drive the FSM and republishes the current state
on /conversation/guide/state so other nodes can react (LED, suppressing the
LLM, etc.).

Speech for guide events ("Tôi sẽ dẫn bạn đến phòng X", "Đã đến phòng X rồi
nhé"...) is emitted as a single LlmToken on /conversation/llm/tokens so the
TTS worker plays it through the same path as LLM-generated replies.
"""

import threading

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from conversation_msgs.msg import GuideState, LlmToken
from conversation_msgs.srv import StartGuide

from conversation_pipeline.waypoint_matcher import (
    WaypointMatcher,
    resolve_aliases_path,
    resolve_waypoints_path,
)


_TRANSIENT_LOCAL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1,
)

STATE_IDLE = 'IDLE'
STATE_NAVIGATING = 'NAVIGATING'
STATE_ARRIVED = 'ARRIVED'
STATE_RETURNING = 'RETURNING'
STATE_FAILED = 'FAILED'
STATE_CANCELLED = 'CANCELLED'

# Convention: starting a guide with this room name means "go back to base".
HOME_WAYPOINT = 'diem_don_khach'

# Friendly Vietnamese names per waypoint, used in spoken confirmations.
_FRIENDLY_NAMES = {
    'diem_don_khach': 'điểm đón khách',
    'phong_robot': 'phòng thực hành',
    'phong_thay_tien': 'phòng thầy Tiến',
    'phong_plc': 'phòng PLC',
    'nha_ve_sinh': 'nhà vệ sinh',
}


def _friendly_name(key: str) -> str:
    return _FRIENDLY_NAMES.get(key, key.replace('_', ' '))


class GuideNode(Node):
    def __init__(self):
        super().__init__('guide_node')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('aliases_file', '')
        self.declare_parameter(
            'navigate_action', '/navigate_to_pose'
        )
        self.declare_parameter('action_server_timeout_s', 5.0)
        self.declare_parameter('arrival_dwell_s', 1.0)

        wp_path = resolve_waypoints_path(self.get_parameter('waypoints_file').value)
        aliases_path = resolve_aliases_path(self.get_parameter('aliases_file').value)
        self._matcher = WaypointMatcher.from_files(wp_path, aliases_path)
        self.get_logger().info(
            f'Loaded {len(self._matcher.waypoints)} waypoints from {wp_path}'
        )
        self.get_logger().info(
            f'Loaded aliases for {len(self._matcher.aliases)} rooms from {aliases_path}'
        )

        self._lock = threading.Lock()
        self._state = STATE_IDLE
        self._current_room: str = ''
        self._goal_handle = None  # rclpy ClientGoalHandle, set when goal accepted

        cb = ReentrantCallbackGroup()

        self._pub_state = self.create_publisher(
            GuideState, '/conversation/guide/state', _TRANSIENT_LOCAL
        )
        self._pub_speak = self.create_publisher(
            LlmToken, '/conversation/llm/tokens', 100
        )

        self.create_service(
            StartGuide, '/conversation/guide/start',
            self._handle_start, callback_group=cb,
        )
        self.create_service(
            Trigger, '/conversation/guide/cancel',
            self._handle_cancel, callback_group=cb,
        )

        nav_action = self.get_parameter('navigate_action').value
        self._client = ActionClient(self, NavigateToPose, nav_action, callback_group=cb)

        self._publish_state()

        self._pub_ready = self.create_publisher(
            Bool, '/conversation/guide/ready', _TRANSIENT_LOCAL
        )
        self._pub_ready.publish(Bool(data=True))
        self.get_logger().info('Guide node ready.')

    # ── Service handlers ────────────────────────────────────────────────────

    def _handle_start(self, request, response):
        target_text = (request.room_name or '').strip()
        key = self._matcher.find(target_text)
        if key is None:
            response.ok = False
            response.message = f'no waypoint matched "{target_text}"'
            self.get_logger().warn(response.message)
            return response

        # Gate on Nav2 FIRST. If the action server isn't up, send nothing and
        # change nothing — no goal, no state change, no spoken intro. The robot
        # just stays put instead of announcing (or attempting) a trip it cannot
        # make. This is the single chokepoint to Nav2, so gating here covers
        # every caller (session_node end-of-session return, LLM navigate_to_room).
        timeout = float(self.get_parameter('action_server_timeout_s').value)
        if not self._client.wait_for_server(timeout_sec=timeout):
            self.get_logger().warn(
                'Nav2 action server not available — ignoring guide request.'
            )
            # No goal, no state change — but say ONE short sentence so the
            # operator knows the trip didn't happen because Nav2 is off.
            self._speak('Hiện tại mình chưa di chuyển được, vì hệ thống dẫn đường chưa được bật.')
            response.ok = False
            response.message = 'nav2 unavailable'
            return response

        with self._lock:
            if self._state in (STATE_NAVIGATING, STATE_RETURNING):
                response.ok = False
                response.message = f'already busy ({self._state})'
                return response
            new_state = STATE_RETURNING if key == HOME_WAYPOINT else STATE_NAVIGATING
            self._state = new_state
            self._current_room = key

        self._publish_state()
        if new_state != STATE_RETURNING:
            self._speak(self._intro_phrase(new_state, key))

        goal = self._build_goal(key)
        send_future = self._client.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_response)

        response.ok = True
        response.message = f'navigating to {key}'
        return response

    def _handle_cancel(self, request, response):
        with self._lock:
            handle = self._goal_handle
            state = self._state
        if handle is None or state not in (STATE_NAVIGATING, STATE_RETURNING):
            response.success = False
            response.message = f'no active goal (state={state})'
            return response
        self.get_logger().info('Cancelling current Nav2 goal.')
        handle.cancel_goal_async()  # result callback will fire with CANCELED
        response.success = True
        response.message = 'cancel requested'
        return response

    # ── Action client callbacks ─────────────────────────────────────────────

    def _on_goal_response(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Nav2 rejected the goal.')
            self._speak('Xin lỗi, hệ thống dẫn đường không nhận yêu cầu.')
            self._finish(STATE_FAILED)
            return
        with self._lock:
            self._goal_handle = handle
        self.get_logger().info('Goal accepted by Nav2.')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        result = future.result()
        status = result.status if result is not None else GoalStatus.STATUS_UNKNOWN
        with self._lock:
            self._goal_handle = None
            prev_state = self._state
            room = self._current_room

        if status == GoalStatus.STATUS_SUCCEEDED:
            if prev_state == STATE_RETURNING:
                self._finish(STATE_IDLE)
            else:
                self._speak(f'Đã đến {_friendly_name(room)} rồi nhé.')
                self._finish(STATE_ARRIVED)
        elif status == GoalStatus.STATUS_CANCELED:
            self._speak('Tôi đã dừng lại.')
            self._finish(STATE_CANCELLED)
        else:
            self.get_logger().warn(f'Nav2 result status={status}')
            self._speak('Xin lỗi, tôi chưa đến được nơi cần đến.')
            self._finish(STATE_FAILED)

    # ── Helpers ─────────────────────────────────────────────────────────────

    def _build_goal(self, key: str) -> NavigateToPose.Goal:
        wp = self._matcher.waypoints[key]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        goal.pose.pose.position.z = float(wp.get('z', 0.0))
        goal.pose.pose.orientation.x = float(wp.get('qx', 0.0))
        goal.pose.pose.orientation.y = float(wp.get('qy', 0.0))
        goal.pose.pose.orientation.z = float(wp.get('qz', 0.0))
        goal.pose.pose.orientation.w = float(wp.get('qw', 1.0))
        return goal

    @staticmethod
    def _intro_phrase(state: str, key: str) -> str:
        if state == STATE_RETURNING:
            return 'Mình sẽ quay về điểm đón khách nhé, bạn chờ chút.'
        return f'Mình sẽ dẫn bạn đến {_friendly_name(key)} ngay.'

    def _finish(self, terminal: str) -> None:
        """Move to a terminal state (ARRIVED/IDLE/FAILED/CANCELLED) and publish."""
        with self._lock:
            self._state = terminal
            if terminal != STATE_ARRIVED:
                self._current_room = ''
        self._publish_state()

    def _publish_state(self) -> None:
        msg = GuideState()
        with self._lock:
            msg.state = self._state
            msg.room_name = self._current_room
        self._pub_state.publish(msg)
        self.get_logger().info(f'Guide state → {msg.state} ({msg.room_name or "—"})')

    def _speak(self, text: str) -> None:
        token = LlmToken()
        token.stamp = self.get_clock().now().to_msg()
        token.seq = 0
        token.delta = text
        token.is_first = True
        token.is_last = True
        self._pub_speak.publish(token)


def main(args=None):
    rclpy.init(args=args)
    node = GuideNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
