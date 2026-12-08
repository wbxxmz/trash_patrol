#!/usr/bin/env python3
"""CP-M1-06 恢复失败证据：构造不可穿越的闭环障碍，验证
BLOCKED/受阻 -> RECOVERING（≤3 次）-> FAILED + E1003；
再验证规划层不可达仍为 E1001（不进入恢复）。"""
import sys
import time

import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import NavState
from trash_patrol_interfaces.srv import NavGoto

NAVIGATING = 1
RECOVERING = 4
FAILED = 5
E1001 = 1001
E1003 = 1003


def wall_xml(name, size_x, size_y):
    return (
        '<sdf version="1.6"><model name="' + name + '">'
        '<static>true</static><link name="link">'
        '<collision name="collision"><geometry><box><size>'
        f'{size_x} {size_y} 0.7'
        '</size></box></geometry></collision>'
        '<visual name="visual"><geometry><box><size>'
        f'{size_x} {size_y} 0.7'
        '</size></box></geometry></visual>'
        '</link></model></sdf>')


class RecoveryFailTest(Node):
    def __init__(self):
        super().__init__('recovery_fail_test')
        self._goto = self.create_client(
            NavGoto, '/trash_patrol/nav/goto')
        self._stop = self.create_client(
            Trigger, '/trash_patrol/nav/stop')
        self._spawn = self.create_client(
            SpawnEntity, '/spawn_entity')
        self._delete = self.create_client(
            DeleteEntity, '/delete_entity')

        self._state = None
        self._error = None
        self._task_id = ''
        self._transitions = []
        self.create_subscription(
            NavState, '/trash_patrol/nav/state', self._on_state, 10)

    def _on_state(self, msg):
        snapshot = (msg.state, msg.error_code)
        if not self._transitions or self._transitions[-1] != snapshot:
            self._transitions.append(snapshot)
        self._state = msg.state
        self._error = msg.error_code
        self._task_id = msg.task_id

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_service(self, client, name):
        if not client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError(f'服务不可用: {name}')

    def call(self, client, request, timeout=10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'服务无响应: {client.srv_name}')
        return future.result()

    def do_stop(self):
        self.call(self._stop, Trigger.Request())
        self.spin_for(0.3)

    def goto_place(self, place):
        request = NavGoto.Request()
        request.level = 1
        request.task_id = f'e1003-{place}'
        request.place_name = place
        request.tolerance_m = 0.15
        request.valid_until.sec = 2147483647
        response = self.call(self._goto, request)
        if not response.accepted:
            raise RuntimeError(
                f'goto 被拒绝: {place} code={response.reject_code}')

    def goto_pose(self, x, y):
        request = NavGoto.Request()
        request.level = 2
        request.task_id = 'e1001-unreachable'
        request.target.header.frame_id = 'map'
        request.target.header.stamp = self.get_clock().now().to_msg()
        request.target.pose.position.x = x
        request.target.pose.position.y = y
        request.target.pose.orientation.w = 1.0
        request.tolerance_m = 0.15
        request.valid_until.sec = 2147483647
        response = self.call(self._goto, request)
        if not response.accepted:
            raise RuntimeError(f'L2 goto 被拒绝 code={response.reject_code}')

    def wait_state(self, target, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin_for(0.2)
            if self._state == target:
                return True
        return False

    def wait_terminal(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin_for(0.2)
            if self._state == FAILED:
                return True
        return False

    def spawn_wall(self, name, x, y, size_x, size_y):
        request = SpawnEntity.Request()
        request.name = name
        request.reference_frame = 'world'
        request.initial_pose.position.x = x
        request.initial_pose.position.y = y
        request.initial_pose.position.z = 0.35
        request.initial_pose.orientation.w = 1.0
        request.xml = wall_xml(name, size_x, size_y)
        if not self.call(self._spawn, request).success:
            raise RuntimeError(f'放置 {name} 失败')

    def delete(self, name):
        request = DeleteEntity.Request()
        request.name = name
        self.call(self._delete, request, timeout=5.0)


def main():
    rclpy.init()
    node = RecoveryFailTest()
    failures = []
    walls = []
    try:
        for client, name in (
                (node._goto, '/trash_patrol/nav/goto'),
                (node._stop, '/trash_patrol/nav/stop'),
                (node._spawn, '/spawn_entity'),
                (node._delete, '/delete_entity')):
            node.wait_service(client, name)

        # 阶段一：把目标点用四面墙围死，只能失败
        node.do_stop()
        node.goto_place('collection_point')
        if not node.wait_state(2, 90.0):
            raise RuntimeError('前置到达 collection_point 失败')
        node.spin_for(0.5)

        ring = [
            ('e1003_n', 3.0, 1.0, 2.6, 0.3),
            ('e1003_s', 3.0, -1.0, 2.6, 0.3),
            ('e1003_w', 2.0, 0.0, 0.3, 2.6),
            ('e1003_e', 4.0, 0.0, 0.3, 2.6),
        ]
        for name, x, y, sx, sy in ring:
            node.spawn_wall(name, x, y, sx, sy)
            walls.append(name)
        node.spin_for(1.5)

        node._transitions = []
        node._state = None
        node.goto_place('search_area')
        ok = node.wait_terminal(420.0)
        states = [s for s, _ in node._transitions]
        recovering_count = states.count(RECOVERING)

        print(f'阶段一 状态序列: {node._transitions}')
        if not ok:
            failures.append('未在 420 s 内进入 FAILED')
        if node._error != E1003:
            failures.append(f'失败码应为 {E1003}，实际 {node._error}')
        if recovering_count < 3:
            failures.append(f'RECOVERING 出现 {recovering_count} 次，应 ≥3')
        if NAVIGATING not in states:
            failures.append('缺少 NAVIGATING 状态')

        # 阶段二：规划层不可达，应直接 E1001，不进入恢复
        for name in walls:
            node.delete(name)
        walls = []
        node.do_stop()
        node._transitions = []
        node._state = None
        node.goto_pose(50.0, 50.0)
        node.wait_terminal(90.0)
        print(f'阶段二 状态序列: {node._transitions}')
        if node._error != E1001:
            failures.append(f'不可达应报 {E1001}，实际 {node._error}')
        if RECOVERING in [s for s, _ in node._transitions]:
            failures.append('不可达场景不应进入 RECOVERING')
    except (RuntimeError, TimeoutError) as error:
        failures.append(str(error))
    finally:
        for name in walls:
            try:
                node.delete(name)
            except RuntimeError:
                pass
        try:
            node.do_stop()
        except RuntimeError:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if failures:
        for item in failures:
            print(f'FAIL: {item}')
        print('结果: FAILED')
        return 1
    print('结果: PASSED（E1003 与 E1001 均符合契约）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
