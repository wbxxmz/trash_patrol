#!/usr/bin/env python3
"""M1 补充证据采集：CP-M1-06/07/10/11。

前置：./scripts/trash-patrol-ctl.sh start sim nav   （不启 arm，用于验证 E1006 超时）
用法：python3 scripts/m1_evidence.py [--out logs/m1-evidence/evidence.json]
"""
import argparse
import json
import os
import time

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import NavState
from trash_patrol_interfaces.srv import NavGoto, NavStatus

STATE_NAMES = {
    0: 'IDLE', 1: 'NAVIGATING', 2: 'ARRIVED',
    3: 'BLOCKED', 4: 'RECOVERING', 5: 'FAILED',
}
ERR_NAMES = {
    1001: 'E1001', 1002: 'E1002', 1003: 'E1003', 1004: 'E1004',
    1005: 'E1005', 1006: 'E1006', 1010: 'E1010',
}


def time_msg(sec):
    sec = float(sec)
    return TimeMsg(sec=int(sec), nanosec=int((sec - int(sec)) * 1e9))


class Evidence(Node):
    def __init__(self):
        # 与 nav_manager 一致使用仿真时钟，否则 valid_until 比较会错位
        super().__init__(
            'm1_evidence',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.state = None
        self.state_count = 0
        self.cmds = []  # (monotonic, linear_x)
        self.goto_cli = self.create_client(
            NavGoto, '/trash_patrol/nav/goto')
        self.stop_cli = self.create_client(
            Trigger, '/trash_patrol/nav/stop')
        self.status_cli = self.create_client(
            NavStatus, '/trash_patrol/nav/status')
        self.create_subscription(
            NavState, '/trash_patrol/nav/state', self._on_state, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 50)

    def _on_state(self, msg):
        self.state = msg
        self.state_count += 1

    def _on_cmd(self, msg):
        self.cmds.append((time.monotonic(), msg.linear.x))
        # 只保留最近 2000 条
        if len(self.cmds) > 2000:
            self.cmds = self.cmds[-2000:]

    def wait_services(self, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if (self.goto_cli.wait_for_service(timeout_sec=0.5)
                    and self.stop_cli.wait_for_service(timeout_sec=0.5)
                    and self.status_cli.wait_for_service(timeout_sec=0.5)):
                return True
        return False

    def now_sec(self):
        return max(0.0, self.get_clock().now().nanoseconds / 1e9)

    def wait_sim_clock(self, timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds > 0:
                return True
        return False

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_state(self, pred, timeout=90.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state is not None and pred(self.state):
                return self.state
        return self.state

    def call_goto(self, level, task_id, place='', target=None,
                  valid_in=120.0, tolerance=0.0):
        req = NavGoto.Request()
        req.level = level
        req.task_id = task_id
        req.place_name = place
        req.tolerance_m = tolerance
        req.valid_until = time_msg(self.now_sec() + valid_in)
        if target is not None:
            t = PoseStamped()
            t.header.frame_id = 'map'
            t.pose.position.x = float(target[0])
            t.pose.position.y = float(target[1])
            t.pose.orientation.w = 1.0
            req.target = t
        fut = self.goto_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result()

    def call_stop(self):
        fut = self.stop_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result()

    def call_status(self):
        fut = self.status_cli.call_async(NavStatus.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result()


def record(results, checkpoint, name, expected, actual, passed, note=''):
    results.append({
        'checkpoint': checkpoint,
        'name': name,
        'expected': expected,
        'actual': actual,
        'passed': bool(passed),
        'note': note,
    })
    print(f"[{'PASS' if passed else 'FAIL'}] {checkpoint} {name}: "
          f"expect={expected} actual={actual} {note}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='logs/m1-evidence/evidence.json')
    args = parser.parse_args()

    rclpy.init()
    node = Evidence()
    results = []
    try:
        if not node.wait_services(30.0):
            print('服务未就绪，先执行 ctl start sim nav')
            return 1
        if not node.wait_sim_clock(15.0):
            print('/clock 未就绪，仿真时间不可用')
            return 1

        # --- CP-M1-07a 目标已过期：直接拒绝 ---
        resp = node.call_goto(1, 'ev-expired', 'search_area', valid_in=-1.0)
        record(results, 'CP-M1-07', '已过期目标拒绝',
               'accepted=False reject_code=3',
               f'accepted={resp.accepted} reject_code={resp.reject_code}',
               (not resp.accepted) and resp.reject_code == 3)

        # --- CP-M1-07b 导航中目标过期 → BLOCKED + E1004 ---
        node.call_goto(1, 'ev-expire-mid', 'search_area', valid_in=2.0)
        st = node.wait_state(
            lambda s: s.state == 3, timeout=15.0)
        code = int(st.error_code) if st else -1
        record(results, 'CP-M1-07', '导航中过期 → BLOCKED+E1004',
               'state=BLOCKED error=E1004',
               f'state={STATE_NAMES.get(st.state)} error={ERR_NAMES.get(code, code)}',
               st is not None and st.state == 3 and code == 1004)
        node.call_stop()
        node.spin_for(0.5)

        # --- CP-M1-10 运动中 stop 软停时延 ---
        node.call_goto(1, 'ev-stop', 'search_area', valid_in=120.0)
        st = node.wait_state(lambda s: s.state == 1, timeout=10.0)
        moved = False
        t_wait = time.monotonic() + 10.0
        while time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.cmds and abs(node.cmds[-1][1]) > 0.05:
                moved = True
                break
        t0 = time.monotonic()
        node.call_stop()
        latency_ms = None
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            for ts, lin in node.cmds:
                if ts > t0 and abs(lin) < 1e-6:
                    latency_ms = (ts - t0) * 1000.0
                    break
            if latency_ms is not None:
                break
        record(results, 'CP-M1-10', '运动中 stop 软停',
               '≤100 ms 速度归零',
               f'{latency_ms:.1f} ms' if latency_ms is not None else '未观测到归零',
               moved and latency_ms is not None and latency_ms <= 100.0,
               note='' if moved else '未观测到运动，无法计时')
        node.spin_for(0.5)

        # --- CP-M1-11 无 arm 响应 → 5 s 后 FAILED+E1006 ---
        node.call_goto(1, 'ev-arm-timeout', 'sim_cyl_far', valid_in=180.0)
        st = node.wait_state(lambda s: s.state == 2, timeout=120.0)
        arrived = st is not None and st.state == 2
        st2 = node.wait_state(lambda s: s.state == 5, timeout=15.0)
        code = int(st2.error_code) if st2 else -1
        record(results, 'CP-M1-11', 'arm/ready 超时',
               '到达后 ≤5s 转 FAILED+E1006',
               f'arrived={arrived} state={STATE_NAMES.get(st2.state)} '
               f'error={ERR_NAMES.get(code, code)}',
               arrived and st2 is not None and st2.state == 5 and code == 1006)
        node.call_stop()
        node.spin_for(0.5)

        # --- CP-M1-06 负向：不可达目标实际行为（记录真实错误码）---
        node.call_goto(2, 'ev-unreachable', '', target=(50.0, 50.0),
                       valid_in=180.0)
        st = node.wait_state(lambda s: s.state == 5, timeout=90.0)
        code = int(st.error_code) if st else -1
        record(results, 'CP-M1-06', '不可达目标的实际错误码（负向证据）',
               '契约要求 E1003（恢复失败）',
               f'state={STATE_NAMES.get(st.state)} '
               f'error={ERR_NAMES.get(code, code)}',
               False,
               note='当前实现统一映射 E1001，E1003/RECOVERING 无触发路径，'
                    '按约定留 M4 T4.4 补齐')
        node.call_stop()

        summary = {
            'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
            'state_messages': node.state_count,
            'results': results,
            'passed': all(r['passed'] for r in results
                          if r['checkpoint'] != 'CP-M1-06'),
            'known_gap': [r for r in results if not r['passed']],
        }
        os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"证据已写入 {args.out}")
        print(f"状态消息数 {node.state_count}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
