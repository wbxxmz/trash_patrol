"""集成适配层：把平台 REST 映射为契约 IF-03/04/05/06/08。

已实测（2026-12-08）：
- moveto：PUT /api/core/navigation/v1/actions/moveto，扁平体 {x,y,z,yaw,flags}。
- cancel：PUT /api/core/navigation/v1/cancel_action，空体 {} 取消全部。
- 平台无 X/Y 丢失；但 actions/current 的 status/distance_remaining 不可信
  （distance_remaining 恒等于到原点距离），到达判定必须用「当前位姿 vs 目标」。

安全：enable_motion 默认 false，未确认前 goto 一律拒绝；stop 始终允许（原地取消）。
L0/L1 命名点位依赖真实地图 POI（M2 T2.3），当前仅支持 L2 直接坐标。
"""
import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import NavArrived, NavState
from trash_patrol_interfaces.srv import NavGoto, NavStatus

from . import constants
from .rest_client import RestClient

_POSE_PATH = '/api/core/navigation/v1/pose'
_LOC_PATH = '/api/core/slam/v1/localization/status'
_ACTION_PATH = '/api/core/motion/v1/actions/current'
_BATTERY_PATH = '/api/core/system/v1/battery/pack'
_MOVE_TO_PATH = '/api/core/navigation/v1/actions/moveto'
_CANCEL_PATH = '/api/core/navigation/v1/cancel_action'

_FLAG_MOVE_WITH_THETA = 1


class NavAdapter(Node):
    def __init__(self):
        super().__init__('nav_adapter')

        self.declare_parameter('base_url', 'http://10.42.0.142:9090')
        self.declare_parameter('request_timeout_sec', 2.0)
        self.declare_parameter('poll_rate_hz', 2.0)
        self.declare_parameter('state_rate_hz', 2.0)
        self.declare_parameter('default_tolerance_m', 0.15)
        self.declare_parameter('enable_motion', False)

        self._base_url = str(self.get_parameter('base_url').value)
        self._timeout = float(self.get_parameter('request_timeout_sec').value)
        self._poll_rate = max(0.5, float(self.get_parameter('poll_rate_hz').value))
        self._state_rate = max(2.0, float(self.get_parameter('state_rate_hz').value))
        self._default_tol = float(self.get_parameter('default_tolerance_m').value)
        self._motion = bool(self.get_parameter('enable_motion').value)

        self._client = RestClient(self._base_url, self._timeout, self.get_logger())
        self._lock = threading.Lock()
        self._goal = None  # dict(x,y,yaw,tolerance,task_id,desc,action_id)
        self._cache = {
            'state': constants.IDLE,
            'task_id': '',
            'goal_desc': '',
            'remaining_m': 0.0,
            'error_code': constants.OK,
            'pose': None,
            'xy': None,
        }

        self.create_service(NavGoto, '/trash_patrol/nav/goto', self._handle_goto)
        self.create_service(Trigger, '/trash_patrol/nav/stop', self._handle_stop)
        self.create_service(NavStatus, '/trash_patrol/nav/status', self._handle_status)

        self._state_pub = self.create_publisher(
            NavState, '/trash_patrol/nav/state', 10)
        self._arrived_pub = self.create_publisher(
            NavArrived, '/trash_patrol/nav/arrived', 10)

        self.create_timer(1.0 / self._poll_rate, self._poll)
        self.create_timer(1.0 / self._state_rate, self._publish_state)

        self.get_logger().info(
            f'nav_adapter 已启动 base_url={self._base_url} '
            f'enable_motion={self._motion}')

    # ── 平台 REST 轮询与到达判定 ──────────────────────────────
    def _poll(self):
        pose = self._client.get(_POSE_PATH)
        loc = self._client.get(_LOC_PATH)

        xy = None
        with self._lock:
            if pose is not None:
                msg = self._pose_from_rest(pose)
                self._cache['pose'] = msg
                xy = (msg.pose.position.x, msg.pose.position.y)
                self._cache['xy'] = xy
            if loc is not None:
                self._cache['slam_status'] = loc.get('slam_status')
            goal = self._goal

        if goal is None or xy is None:
            return
        dist = math.hypot(xy[0] - goal['x'], xy[1] - goal['y'])
        with self._lock:
            self._cache['remaining_m'] = dist
        if dist <= goal['tolerance']:
            self._finish_arrival(dist)

    def _finish_arrival(self, dist):
        with self._lock:
            goal = self._goal
            if goal is None:
                return
            self._goal = None
            self._cache['state'] = constants.ARRIVED
            self._cache['remaining_m'] = 0.0
            self._cache['error_code'] = constants.OK
            final_pose = self._cache['pose']

        msg = NavArrived()
        msg.task_id = goal['task_id']
        if final_pose is not None:
            msg.final_pose = final_pose
            yaw = self._yaw_from_msg(final_pose)
            msg.goal_error_yaw = abs(self._angle_diff(yaw, goal['yaw']))
        msg.goal_error_m = dist
        msg.stamp = self.get_clock().now().to_msg()
        self._arrived_pub.publish(msg)

        # 平台动作可能仍停在 running，主动取消清理
        self._client.put(_CANCEL_PATH, {})
        self.get_logger().info(
            f"到达 task_id={goal['task_id']} 误差={dist:.3f}m")

    @staticmethod
    def _pose_from_rest(data):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(data.get('x', 0.0))
        msg.pose.position.y = float(data.get('y', 0.0))
        msg.pose.position.z = 0.0
        yaw = float(data.get('yaw', 0.0))
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    @staticmethod
    def _yaw_from_msg(msg):
        return 2.0 * math.atan2(
            msg.pose.orientation.z, msg.pose.orientation.w)

    @staticmethod
    def _angle_diff(a, b):
        return math.atan2(math.sin(a - b), math.cos(a - b))

    def _snapshot(self):
        with self._lock:
            pose = self._cache['pose']
            out = PoseStamped()
            out.header.frame_id = 'map'
            now = self.get_clock().now().to_msg()
            out.header.stamp = now
            if pose is not None:
                out.pose = pose.pose
            return (self._cache['state'], self._cache['task_id'],
                    self._cache['goal_desc'], self._cache['remaining_m'],
                    self._cache['error_code'], out, now)

    def _publish_state(self):
        state, task_id, desc, remaining, err, pose, now = self._snapshot()
        msg = NavState()
        msg.state = state
        msg.task_id = task_id
        msg.goal_desc = desc
        msg.remaining_m = remaining
        msg.error_code = err
        msg.pose = pose
        msg.stamp = now
        self._state_pub.publish(msg)

    # ── 契约服务 ─────────────────────────────────────────────
    def _handle_status(self, request, response):
        state, task_id, desc, remaining, err, pose, now = self._snapshot()
        response.state = state
        response.task_id = task_id
        response.goal_desc = desc
        response.remaining_m = remaining
        response.error_code = err
        response.pose = pose
        response.stamp = now
        return response

    def _handle_goto(self, request, response):
        response.task_id = request.task_id
        response.accepted = False

        if not request.task_id:
            response.reject_code = constants.REJECT_INVALID_POSE
            return response

        with self._lock:
            state = self._cache['state']
        if state not in (constants.IDLE, constants.ARRIVED):
            response.reject_code = constants.REJECT_BUSY
            return response

        target = self._resolve_target(request)
        if target is None:
            response.reject_code = self._last_reject
            return response
        tx, ty, tyaw = target

        vu = request.valid_until
        if vu.sec == 0 and vu.nanosec == 0:
            response.reject_code = constants.REJECT_EXPIRED
            return response
        if vu.sec * 10 ** 9 + vu.nanosec <= self.get_clock().now().nanoseconds:
            response.reject_code = constants.REJECT_EXPIRED
            return response

        if not self._motion:
            self.get_logger().warning(
                'motion disabled：enable_motion=false，拒绝 goto '
                f'(task_id={request.task_id})')
            response.reject_code = constants.REJECT_BUSY
            return response

        tolerance = (request.tolerance_m if request.tolerance_m > 0.0
                     else self._default_tol)
        body = {'x': tx, 'y': ty, 'z': 0.0, 'yaw': tyaw,
                'flags': _FLAG_MOVE_WITH_THETA}
        result = self._client.put(_MOVE_TO_PATH, body)
        if not result or not result.get('accepted'):
            self.get_logger().error(
                f'平台 moveto 未接受 task_id={request.task_id} resp={result}')
            with self._lock:
                self._cache['state'] = constants.FAILED
                self._cache['error_code'] = constants.GOAL_UNREACHABLE
            response.reject_code = constants.REJECT_BUSY
            return response

        with self._lock:
            self._goal = {
                'x': tx, 'y': ty, 'yaw': tyaw,
                'tolerance': tolerance,
                'task_id': request.task_id,
                'desc': request.place_name,
                'action_id': result.get('action_id', ''),
            }
            self._cache['state'] = constants.NAVIGATING
            self._cache['task_id'] = request.task_id
            self._cache['goal_desc'] = request.place_name
            self._cache['remaining_m'] = math.hypot(
                tx - (self._cache['xy'] or (tx, ty))[0],
                ty - (self._cache['xy'] or (tx, ty))[1])
            self._cache['error_code'] = constants.OK
        response.accepted = True
        response.reject_code = constants.REJECT_ACCEPTED
        self.get_logger().info(
            f'goto 已下发 task_id={request.task_id} '
            f'target=({tx:.3f},{ty:.3f}) action_id={result.get("action_id")}')
        return response

    def _resolve_target(self, request):
        """L2 直接坐标；L0/L1 依赖真实 POI，M2 T2.3 前拒绝。"""
        self._last_reject = constants.REJECT_INVALID_POSE
        if request.level == 2:
            p = request.target
            if p.header.frame_id not in ('', 'map'):
                return None
            vals = (p.pose.position.x, p.pose.position.y,
                    p.pose.orientation.z, p.pose.orientation.w)
            if not all(math.isfinite(v) for v in vals):
                return None
            yaw = 2.0 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)
            return p.pose.position.x, p.pose.position.y, yaw
        if request.level in (0, 1):
            self._last_reject = constants.REJECT_UNKNOWN_PLACE
            self.get_logger().warning(
                f'L{request.level} 点位 {request.place_name} 未配置（M2 T2.3 后启用）')
            return None
        return None

    def _handle_stop(self, request, response):
        # 安全动作：无论 enable_motion，都向平台取消一次
        result = self._client.put(_CANCEL_PATH, {})
        with self._lock:
            self._goal = None
            self._cache['state'] = constants.IDLE
            self._cache['task_id'] = ''
            self._cache['goal_desc'] = ''
            self._cache['remaining_m'] = 0.0
            self._cache['error_code'] = constants.OK
        response.success = bool(result and result.get('success'))
        response.message = 'stopped' if response.success else 'cancel 失败'
        self.get_logger().info(f'stop 已执行 success={response.success}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavAdapter()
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
