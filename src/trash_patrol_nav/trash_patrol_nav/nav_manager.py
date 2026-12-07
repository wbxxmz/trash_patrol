import math

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import NavArrived, NavState
from trash_patrol_interfaces.srv import NavGoto, NavStatus


class NavManager(Node):
    IDLE = 0
    NAVIGATING = 1
    ARRIVED = 2
    BLOCKED = 3
    RECOVERING = 4
    FAILED = 5

    OK = 0
    GOAL_UNREACHABLE = 1001
    LOCALIZATION_LOST = 1002
    RECOVERY_FAILED = 1003
    TARGET_EXPIRED = 1004
    ESTOP = 1005
    TIMEOUT = 1006
    DEPENDENCY_UNAVAILABLE = 1010

    def __init__(self):
        super().__init__('nav_manager')

        self.declare_parameter('places_file', '')
        self.declare_parameter('default_tolerance_m', 0.15)
        self.declare_parameter('state_rate_hz', 5.0)
        # M1 测试钩子：M2 接底盘急停与定位有效性后改为订阅
        self.declare_parameter('estop', False)
        self.declare_parameter('localization_valid', True)

        self._state = self.IDLE
        self._task_id = ''
        self._goal_desc = ''
        self._remaining_m = 0.0
        self._error_code = self.OK
        self._target_pose = None
        self._valid_until = None
        self._goal_handle = None
        self._arrived_published = False
        self._current_pose = PoseStamped()
        self._current_pose.header.frame_id = 'map'
        self._places = {}

        self._load_places()

        self.create_service(
            NavGoto, '/trash_patrol/nav/goto', self._handle_goto)
        self.create_service(
            Trigger, '/trash_patrol/nav/stop', self._handle_stop)
        self.create_service(
            NavStatus, '/trash_patrol/nav/status', self._handle_status)

        self._state_pub = self.create_publisher(
            NavState, '/trash_patrol/nav/state', 10)
        self._arrived_pub = self.create_publisher(
            NavArrived, '/trash_patrol/nav/arrived', 10)
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)

        self._action_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')

        rate = max(2.0, float(self.get_parameter('state_rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_state)
        self.create_timer(0.2, self._check_expiry)

        self.get_logger().info('nav_manager 已启动，状态 IDLE')

    def _load_places(self):
        path = self.get_parameter('places_file').value
        if not path:
            self.get_logger().warning('places_file 未设置，L0/L1 不可用')
            return
        try:
            with open(path, 'r', encoding='utf-8') as stream:
                data = yaml.safe_load(stream) or {}
            self._places = dict(data.get('places', {}))
            self.get_logger().info(
                f'已加载 {len(self._places)} 个地点: {path}')
        except Exception as exc:
            self.get_logger().error(f'加载 places_file 失败: {exc}')

    def _handle_goto(self, request, response):
        response.task_id = request.task_id

        if not request.task_id:
            return self._reject(response, 4)
        if self._state not in (self.IDLE, self.ARRIVED):
            return self._reject(response, 1)
        if bool(self.get_parameter('estop').value):
            return self._reject(response, 5)
        if not bool(self.get_parameter('localization_valid').value):
            return self._reject(response, 6)

        now = self.get_clock().now()
        if request.valid_until.sec == 0 and request.valid_until.nanosec == 0:
            return self._reject(response, 3)
        valid_until = Time.from_msg(request.valid_until)
        if valid_until <= now:
            return self._reject(response, 3)

        pose, reason = self._resolve_pose(request)
        if pose is None:
            return self._reject(response, reason)

        pose.header.frame_id = 'map'
        pose.header.stamp = now.to_msg()

        self._state = self.NAVIGATING
        self._task_id = request.task_id
        self._goal_desc = (
            request.place_name if request.level in (0, 1)
            else f'L2:{pose.pose.position.x:.2f},{pose.pose.position.y:.2f}')
        self._target_pose = pose
        self._valid_until = valid_until
        self._error_code = self.OK
        self._arrived_published = False
        self._remaining_m = self._distance(
            self._current_pose.pose, pose.pose)

        response.accepted = True
        response.reject_code = 0

        self.get_logger().info(
            f'接受 goto: task={self._task_id} goal={self._goal_desc} '
            f'state=NAVIGATING')
        self._send_goal(pose)
        return response

    def _resolve_pose(self, request):
        if request.level in (0, 1):
            place = self._places.get(request.place_name)
            if not isinstance(place, dict):
                return None, 2
            try:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = float(place['x'])
                pose.pose.position.y = float(place['y'])
                yaw = float(place.get('yaw', 0.0))
                pose.pose.orientation.z = math.sin(yaw / 2.0)
                pose.pose.orientation.w = math.cos(yaw / 2.0)
            except (KeyError, TypeError, ValueError):
                return None, 4
            if not self._pose_is_finite(pose):
                return None, 4
            return pose, 0

        if request.level == 2:
            pose = request.target
            if pose.header.frame_id != 'map':
                return None, 4
            if not self._pose_is_finite(pose):
                return None, 4
            return pose, 0

        # L3 路线覆盖不在 M1 范围
        return None, 4

    def _send_goal(self, pose):
        if not self._action_client.server_is_ready():
            self.get_logger().error('Nav2 navigate_to_pose 不可用')
            self._fail(self.DEPENDENCY_UNAVAILABLE)
            return

        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self._action_client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'发送目标失败: {exc}')
            self._fail(self.DEPENDENCY_UNAVAILABLE)
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Nav2 拒绝目标')
            self._fail(self.GOAL_UNREACHABLE)
            return

        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._result_cb)

    def _feedback_cb(self, feedback_msg):
        if self._state != self.NAVIGATING:
            return
        self._remaining_m = float(
            feedback_msg.feedback.distance_remaining)

    def _result_cb(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'获取导航结果失败: {exc}')
            self._fail(self.DEPENDENCY_UNAVAILABLE)
            return

        if self._state == self.IDLE:
            return

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self._state = self.ARRIVED
            self._remaining_m = 0.0
            self._error_code = self.OK
            self.get_logger().info(
                f'到达目标: task={self._task_id} state=ARRIVED')
            self._publish_arrived()
        elif result.status == GoalStatus.STATUS_CANCELED:
            self._fail(self.DEPENDENCY_UNAVAILABLE)
        else:
            self._fail(self.GOAL_UNREACHABLE)

        self._goal_handle = None

    def _handle_stop(self, request, response):
        del request
        self._cancel_goal()
        self._publish_zero()

        self._state = self.IDLE
        self._task_id = ''
        self._goal_desc = ''
        self._remaining_m = 0.0
        self._error_code = self.OK
        self._target_pose = None
        self._valid_until = None
        self._arrived_published = False

        response.success = True
        response.message = 'stopped'
        self.get_logger().info('收到 stop，状态 IDLE')
        return response

    def _handle_status(self, request, response):
        del request
        response.state = self._state
        response.task_id = self._task_id
        response.goal_desc = self._goal_desc
        response.remaining_m = float(self._remaining_m)
        response.error_code = int(self._error_code)
        response.pose = self._copy_pose()
        response.stamp = self.get_clock().now().to_msg()
        return response

    def _publish_state(self):
        msg = NavState()
        msg.state = self._state
        msg.task_id = self._task_id
        msg.goal_desc = self._goal_desc
        msg.remaining_m = float(self._remaining_m)
        msg.error_code = int(self._error_code)
        msg.pose = self._copy_pose()
        msg.stamp = self.get_clock().now().to_msg()
        self._state_pub.publish(msg)

    def _publish_arrived(self):
        if self._arrived_published or self._target_pose is None:
            return
        self._arrived_published = True

        current = self._copy_pose()
        msg = NavArrived()
        msg.task_id = self._task_id
        msg.final_pose = current
        msg.goal_error_m = self._distance(
            current.pose, self._target_pose.pose)
        current_yaw = self._yaw(current.pose.orientation)
        target_yaw = self._yaw(self._target_pose.pose.orientation)
        msg.goal_error_yaw = math.atan2(
            math.sin(target_yaw - current_yaw),
            math.cos(target_yaw - current_yaw))
        msg.stamp = self.get_clock().now().to_msg()
        self._arrived_pub.publish(msg)

    def _check_expiry(self):
        if self._state != self.NAVIGATING or self._valid_until is None:
            return
        if self.get_clock().now() <= self._valid_until:
            return

        self.get_logger().warning(
            f'目标过期: task={self._task_id} state=BLOCKED')
        self._cancel_goal()
        self._publish_zero()
        self._state = self.BLOCKED
        self._error_code = self.TARGET_EXPIRED

    def _amcl_cb(self, msg):
        self._current_pose.header = msg.header
        self._current_pose.pose = msg.pose.pose

    def _cancel_goal(self):
        if self._goal_handle is None:
            return
        self._goal_handle.cancel_goal_async()
        self._goal_handle = None

    def _publish_zero(self):
        zero = Twist()
        for _ in range(3):
            self._cmd_pub.publish(zero)

    def _reject(self, response, code):
        response.accepted = False
        response.reject_code = code
        self.get_logger().warning(
            f'拒绝 goto: task={response.task_id} reject_code={code}')
        return response

    def _fail(self, code):
        self._state = self.FAILED
        self._error_code = code
        self._remaining_m = 0.0
        self._publish_zero()
        self.get_logger().error(
            f'导航失败: task={self._task_id} error=E{code} state=FAILED')

    def _copy_pose(self):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose = self._current_pose.pose
        return pose

    @staticmethod
    def _distance(a, b):
        return math.hypot(
            a.position.x - b.position.x,
            a.position.y - b.position.y)

    @staticmethod
    def _yaw(orientation):
        return math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y
                         + orientation.z * orientation.z))

    def _pose_is_finite(self, pose):
        values = [
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
            pose.pose.orientation.x, pose.pose.orientation.y,
            pose.pose.orientation.z, pose.pose.orientation.w,
        ]
        return all(math.isfinite(value) for value in values)


def main(args=None):
    rclpy.init(args=args)
    node = NavManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
