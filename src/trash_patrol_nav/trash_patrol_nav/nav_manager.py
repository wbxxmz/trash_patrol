import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import (
    ArmReady,
    GraspResult,
    NavArrived,
    NavState,
)
from trash_patrol_interfaces.srv import NavGoto, NavStatus

from . import constants
from .geometry import (
    angle_difference,
    distance,
    pose_is_finite,
    yaw_from_quaternion,
)
from .nav2_client import Nav2Client
from .places import Places
from .state_machine import NavStateMachine


class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')

        self.declare_parameter('places_file', '')
        self.declare_parameter('default_tolerance_m', 0.15)
        self.declare_parameter('state_rate_hz', 5.0)
        self.declare_parameter('arm_ready_timeout_sec', 5.0)
        # 契约 §3.5：清代价地图/旋转/后退，最多 3 次，仍失败上报 E1003
        self.declare_parameter('max_recovery_attempts', 3)
        self.declare_parameter('recovery_delay_sec', 1.0)
        # M1 测试钩子：M2 接底盘急停与定位有效性后改为订阅
        self.declare_parameter('estop', False)
        self.declare_parameter('localization_valid', True)

        self._state = NavStateMachine()
        self._arrived_published = False
        self._arm_ready_pending = False
        self._arm_ready_deadline = None
        self._feedback_seen = False
        self._plan_seen = False
        self._recovery_resend_at = None
        self._places = Places(
            self.get_parameter('places_file').value, self.get_logger())
        self._nav2 = Nav2Client(
            self, self._on_feedback, self._on_result, self._on_rejected)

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
        self.create_subscription(
            ArmReady, '/trash_patrol/arm/ready', self._arm_ready_cb, 10)
        self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.create_subscription(
            GraspResult, '/trash_patrol/arm/grasp_result',
            self._grasp_result_cb, 10)

        self._clear_clients = [
            self.create_client(
                ClearEntireCostmap,
                '/global_costmap/clear_entirely_global_costmap'),
            self.create_client(
                ClearEntireCostmap,
                '/local_costmap/clear_entirely_local_costmap'),
        ]

        rate = max(2.0, float(self.get_parameter('state_rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_state)
        self.create_timer(0.2, self._check_expiry)
        self.create_timer(0.2, self._check_arm_ready)
        self.create_timer(0.2, self._check_recovery)

        self.get_logger().info('nav_manager 已启动，状态 IDLE')

    def _handle_goto(self, request, response):
        response.task_id = request.task_id

        if not request.task_id:
            return self._reject(response, constants.REJECT_INVALID_POSE)
        if not self._state.can_accept_goal():
            return self._reject(response, constants.REJECT_BUSY)
        if bool(self.get_parameter('estop').value):
            return self._reject(response, constants.REJECT_ESTOP)
        if not bool(self.get_parameter('localization_valid').value):
            return self._reject(
                response, constants.REJECT_LOCALIZATION_LOST)

        now = self.get_clock().now()
        # 负值或零值视为无效/过期，避免 Time.from_msg 抛出异常导致节点退出
        if (request.valid_until.sec < 0
                or (request.valid_until.sec == 0
                    and request.valid_until.nanosec == 0)):
            return self._reject(response, constants.REJECT_EXPIRED)
        valid_until = Time.from_msg(request.valid_until)
        if valid_until <= now:
            return self._reject(response, constants.REJECT_EXPIRED)

        pose, reason = self._resolve_pose(request, now)
        if pose is None:
            return self._reject(response, reason)

        pose.header.frame_id = 'map'
        pose.header.stamp = now.to_msg()

        goal_desc = (
            request.place_name if request.level in (0, 1)
            else f'L2:{pose.pose.position.x:.2f},{pose.pose.position.y:.2f}')
        tolerance = request.tolerance_m
        if tolerance <= 0.0:
            tolerance = float(
                self.get_parameter('default_tolerance_m').value)

        self._state.start(
            request.task_id, goal_desc, pose, valid_until, tolerance)
        self._arrived_published = False
        self._arm_ready_pending = False
        self._arm_ready_deadline = None
        self._feedback_seen = False
        self._plan_seen = False
        self._recovery_resend_at = None

        response.accepted = True
        response.reject_code = constants.REJECT_ACCEPTED
        self.get_logger().info(
            f'接受 goto: task={request.task_id} goal={goal_desc} '
            f'state=NAVIGATING')

        if not self._nav2.send(pose):
            self.get_logger().error('Nav2 navigate_to_pose 不可用')
            self._fail(constants.DEPENDENCY_UNAVAILABLE)
        return response

    def _resolve_pose(self, request, now):
        if request.level in (0, 1):
            if not self._places.has(request.place_name):
                return None, constants.REJECT_UNKNOWN_PLACE
            pose = self._places.pose_from_name(
                request.place_name, now.to_msg())
            if pose is None:
                return None, constants.REJECT_INVALID_POSE
            return pose, constants.REJECT_ACCEPTED

        if request.level == 2:
            pose = request.target
            if pose.header.frame_id != 'map' or not pose_is_finite(pose):
                return None, constants.REJECT_INVALID_POSE
            return pose, constants.REJECT_ACCEPTED

        # L3 路线覆盖不在 M1 范围
        return None, constants.REJECT_INVALID_POSE

    def _on_feedback(self, remaining_m):
        self._feedback_seen = True
        self._state.update_remaining(remaining_m)

    def _on_result(self, status):
        # IDLE：已主动停止；BLOCKED：已被过期逻辑取消；RECOVERING：已进入恢复流程
        if self._state.state in (
                constants.IDLE, constants.BLOCKED, constants.RECOVERING):
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._state.arrive()
            timeout = max(
                0.0, float(self.get_parameter('arm_ready_timeout_sec').value))
            self._arm_ready_pending = True
            self._arm_ready_deadline = (
                self.get_clock().now() + Duration(seconds=timeout))
            self.get_logger().info(
                f'到达目标: task={self._state.task_id} state=ARRIVED，'
                f'等待 arm/ready ≤{timeout:.1f}s')
            self._publish_arrived()
        elif status == GoalStatus.STATUS_CANCELED:
            self._fail(constants.DEPENDENCY_UNAVAILABLE)
        else:
            self._handle_abort()

    def _plan_cb(self, msg):
        del msg
        if self._state.state == constants.NAVIGATING:
            self._plan_seen = True

    def _handle_abort(self):
        # 未产生任何全局路径（规划层失败）且尚未恢复：目标不可达 E1001；
        # 已实际执行过则按契约 §3.5 有界恢复，3 次耗尽后 E1003。
        if not self._plan_seen and self._state.recovery_attempts == 0:
            self._fail(constants.GOAL_UNREACHABLE)
            return

        max_attempts = max(
            1, int(self.get_parameter('max_recovery_attempts').value))
        attempt = self._state.recovery_attempts + 1
        if attempt > max_attempts:
            self.get_logger().error(
                f'恢复 {max_attempts} 次仍失败: task={self._state.task_id}')
            self._fail(constants.RECOVERY_FAILED)
            return

        self._state.recover(attempt)
        self._publish_zero()
        self._clear_costmaps()
        delay = max(
            0.2, float(self.get_parameter('recovery_delay_sec').value))
        self._recovery_resend_at = (
            self.get_clock().now() + Duration(seconds=delay))
        self.get_logger().warning(
            f'导航受阻，进入恢复 {attempt}/{max_attempts}: '
            f'task={self._state.task_id} state=RECOVERING')

    def _clear_costmaps(self):
        for client in self._clear_clients:
            if not client.service_is_ready():
                continue
            client.call_async(ClearEntireCostmap.Request())

    def _check_recovery(self):
        if self._state.state != constants.RECOVERING:
            return
        if (self._recovery_resend_at is None
                or self.get_clock().now() < self._recovery_resend_at):
            return

        self._recovery_resend_at = None
        self._feedback_seen = False
        self._plan_seen = False
        if not self._nav2.send(self._state.target_pose):
            self._fail(constants.DEPENDENCY_UNAVAILABLE)
            return
        self._state.resume()
        self.get_logger().info(
            f'恢复后重发目标: task={self._state.task_id} '
            f'attempt={self._state.recovery_attempts} state=NAVIGATING')

    def _on_rejected(self):
        self._fail(constants.GOAL_UNREACHABLE)

    def _handle_stop(self, request, response):
        del request
        self._nav2.cancel()
        self._publish_zero()
        self._state.stop()
        self._arrived_published = False
        self._arm_ready_pending = False
        self._arm_ready_deadline = None
        self._feedback_seen = False
        self._plan_seen = False
        self._recovery_resend_at = None

        response.success = True
        response.message = 'stopped'
        self.get_logger().info('收到 stop，状态 IDLE')
        return response

    def _handle_status(self, request, response):
        del request
        snapshot = self._state.snapshot(self.get_clock().now())
        response.state = snapshot.state
        response.task_id = snapshot.task_id
        response.goal_desc = snapshot.goal_desc
        response.remaining_m = snapshot.remaining_m
        response.error_code = snapshot.error_code
        response.pose = snapshot.pose
        response.stamp = self.get_clock().now().to_msg()
        return response

    def _publish_state(self):
        snapshot = self._state.snapshot(self.get_clock().now())
        msg = NavState()
        msg.state = snapshot.state
        msg.task_id = snapshot.task_id
        msg.goal_desc = snapshot.goal_desc
        msg.remaining_m = snapshot.remaining_m
        msg.error_code = snapshot.error_code
        msg.pose = snapshot.pose
        msg.stamp = self.get_clock().now().to_msg()
        self._state_pub.publish(msg)

    def _publish_arrived(self):
        if self._arrived_published or self._state.target_pose is None:
            return
        self._arrived_published = True

        snapshot = self._state.snapshot(self.get_clock().now())
        target = self._state.target_pose
        current_yaw = yaw_from_quaternion(snapshot.pose.pose.orientation)
        target_yaw = yaw_from_quaternion(target.pose.orientation)

        msg = NavArrived()
        msg.task_id = snapshot.task_id
        msg.final_pose = snapshot.pose
        msg.goal_error_m = distance(snapshot.pose.pose, target.pose)
        msg.goal_error_yaw = angle_difference(target_yaw, current_yaw)
        msg.stamp = self.get_clock().now().to_msg()
        self._arrived_pub.publish(msg)

    def _check_expiry(self):
        now = self.get_clock().now()
        if not self._state.is_expired(now):
            return

        self.get_logger().warning(
            f'目标过期: task={self._state.task_id} state=BLOCKED')
        self._nav2.cancel()
        self._publish_zero()
        self._state.block(constants.TARGET_EXPIRED)

    def _arm_ready_cb(self, msg):
        if not self._arm_ready_pending:
            return
        if msg.task_id != self._state.task_id:
            return
        if not msg.ready:
            self.get_logger().warning(
                f'arm/ready 未就绪: task={msg.task_id} reason={msg.reason}')
            return

        self._arm_ready_pending = False
        self._arm_ready_deadline = None
        self.get_logger().info(
            f'收到 arm/ready: task={msg.task_id} ready=True')

    def _grasp_result_cb(self, msg):
        if msg.task_id != self._state.task_id:
            return
        self.get_logger().info(
            f'收到 grasp_result: task={msg.task_id} result={msg.result} '
            f'failure={msg.failure_reason} retry={msg.retry_index}')

    def _check_arm_ready(self):
        if not self._arm_ready_pending:
            return
        if self._state.state != constants.ARRIVED:
            self._arm_ready_pending = False
            self._arm_ready_deadline = None
            return
        if (self._arm_ready_deadline is not None
                and self.get_clock().now() > self._arm_ready_deadline):
            self._arm_ready_pending = False
            self._arm_ready_deadline = None
            self.get_logger().error(
                f'arm/ready 超时: task={self._state.task_id}')
            self._fail(constants.TIMEOUT)

    def _amcl_cb(self, msg):
        self._state.update_pose(msg.header, msg.pose.pose)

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
        self._state.fail(code)
        self._arm_ready_pending = False
        self._arm_ready_deadline = None
        self._publish_zero()
        self.get_logger().error(
            f'导航失败: task={self._state.task_id} '
            f'error=E{code} state=FAILED')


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
