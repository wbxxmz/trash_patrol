#!/usr/bin/env python3
import argparse
import json
import math
import sys
import time

import rclpy
import yaml
from gazebo_msgs.msg import ContactsState, ModelStates
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

from trash_patrol_interfaces.msg import NavState
from trash_patrol_interfaces.srv import NavGoto, NavStatus


class SimRegression(Node):
    IDLE = 0
    ARRIVED = 2
    FAILED = 5

    def __init__(self, places_file):
        super().__init__('sim_regression')
        with open(places_file, 'r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        self._places = dict(data.get('places', {}))

        self._goto_client = self.create_client(
            NavGoto, '/trash_patrol/nav/goto')
        self._status_client = self.create_client(
            NavStatus, '/trash_patrol/nav/status')
        self._stop_client = self.create_client(
            Trigger, '/trash_patrol/nav/stop')
        self._spawn_client = self.create_client(
            SpawnEntity, '/spawn_entity')
        self._delete_client = self.create_client(
            DeleteEntity, '/delete_entity')
        self._wait_services()

        self._state = self.IDLE
        self._task_id = ''
        self._odom = None
        self._model_pose = None
        self._peak_linear = 0.0
        self._contacts = 0

        self.create_subscription(
            NavState, '/trash_patrol/nav/state', self._on_state, 10)
        self.create_subscription(
            Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(
            Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self._on_models, 10)
        self.create_subscription(
            ContactsState, '/trash_patrol/sim/bumper',
            self._on_contacts, 10)

    def _wait_services(self):
        clients = [
            self._goto_client, self._status_client, self._stop_client,
            self._spawn_client, self._delete_client,
        ]
        for client in clients:
            if not client.wait_for_service(timeout_sec=20.0):
                raise RuntimeError(
                    f'服务不可用: {client.srv_name}')

    def _on_state(self, msg):
        self._state = msg.state
        self._task_id = msg.task_id

    def _on_cmd(self, msg):
        self._peak_linear = max(self._peak_linear, abs(msg.linear.x))

    def _on_odom(self, msg):
        self._odom = msg

    def _on_models(self, msg):
        if 'trash_patrol_sim' not in msg.name:
            return
        index = msg.name.index('trash_patrol_sim')
        self._model_pose = msg.pose[index]

    def _on_contacts(self, msg):
        if msg.states:
            self._contacts += len(msg.states)

    def _spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _call(self, client, request, timeout=10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f'服务超时: {client.srv_name}')
        result = future.result()
        if result is None:
            raise RuntimeError(f'服务无响应: {client.srv_name}')
        return result

    def _stop(self):
        self._call(self._stop_client, Trigger.Request())
        self._spin(0.2)

    def _send_goto(self, place_name, task_id):
        request = NavGoto.Request()
        request.level = 1
        request.task_id = task_id
        request.place_name = place_name
        request.tolerance_m = 0.15
        request.valid_until.sec = 2147483647
        response = self._call(self._goto_client, request)
        if not response.accepted:
            raise RuntimeError(
                f'goto 被拒绝: {place_name} '
                f'reject_code={response.reject_code}')

    def _wait_arrival(self, task_id, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._spin(0.1)
            if self._task_id != task_id:
                continue
            if self._state == self.ARRIVED:
                return True
            if self._state == self.FAILED:
                return False
        return False

    def _goal_error(self, place_name):
        pose = self._model_pose
        if pose is None and self._odom is not None:
            pose = self._odom.pose.pose
        if pose is None:
            return None
        target = self._places.get(place_name)
        if not isinstance(target, dict):
            return None
        return math.hypot(
            pose.position.x - float(target['x']),
            pose.position.y - float(target['y']))

    def _run_goto(self, place_name, task_id, timeout=150.0):
        if self._state == self.FAILED:
            self._stop()
        self._send_goto(place_name, task_id)
        ok = self._wait_arrival(task_id, timeout)
        if not ok:
            self._stop()
        return ok, self._goal_error(place_name) if ok else None

    def _spawn_blocker(self, name):
        if self._odom is None:
            raise RuntimeError('没有 /odom，无法放置障碍')
        pose = self._odom.pose.pose
        yaw = math.atan2(
            2.0 * (pose.orientation.w * pose.orientation.z
                   + pose.orientation.x * pose.orientation.y),
            1.0 - 2.0 * (pose.orientation.y ** 2
                         + pose.orientation.z ** 2))
        request = SpawnEntity.Request()
        request.name = name
        request.reference_frame = 'world'
        request.initial_pose.position.x = (
            pose.position.x + 1.2 * math.cos(yaw))
        request.initial_pose.position.y = (
            pose.position.y + 1.2 * math.sin(yaw))
        request.initial_pose.position.z = 0.35
        request.initial_pose.orientation.w = 1.0
        request.xml = (
            '<sdf version="1.6"><model name="' + name + '">'
            '<static>true</static><link name="link">'
            '<collision name="collision"><geometry><box>'
            '<size>0.6 0.6 0.7</size></box></geometry></collision>'
            '<visual name="visual"><geometry><box>'
            '<size>0.6 0.6 0.7</size></box></geometry></visual>'
            '</link></model></sdf>')
        response = self._call(self._spawn_client, request)
        if not response.success:
            raise RuntimeError(f'放置障碍失败: {response.status_message}')

    def _delete_blocker(self, name):
        request = DeleteEntity.Request()
        request.name = name
        response = self._call(self._delete_client, request)
        if not response.success:
            raise RuntimeError(
                f'删除障碍失败: {response.status_message}')

    def _scenario_l0(self, iterations):
        points = ['collection_point', 'search_area']
        results = []
        for index in range(iterations):
            ok, error = self._run_goto(
                points[index % 2], f'l0-{index}')
            results.append({'ok': ok, 'goal_error_m': error})
            print(
                f'L0 {index + 1}/{iterations}: '
                f'{"ARRIVED" if ok else "FAILED"} '
                f'error={error if error is None else round(error, 3)}')
        return results

    def _scenario_l1(self, iterations):
        points = ['search_area', 'collection_point']
        results = []
        for index in range(iterations):
            ok, error = self._run_goto(
                points[index % len(points)], f'l1-{index}')
            results.append({'ok': ok, 'goal_error_m': error})
            print(
                f'L1 {index + 1}/{iterations}: '
                f'{"ARRIVED" if ok else "FAILED"} '
                f'error={error if error is None else round(error, 3)}')
        return results

    def _scenario_static(self, iterations):
        points = ['collection_point', 'sim_box1_far']
        results = []
        contacts_before = self._contacts
        for index in range(iterations):
            ok, error = self._run_goto(
                points[index % 2], f'static-{index}')
            results.append({'ok': ok, 'goal_error_m': error})
            print(
                f'STATIC {index + 1}/{iterations}: '
                f'{"ARRIVED" if ok else "FAILED"} '
                f'error={error if error is None else round(error, 3)}')
        return results, self._contacts - contacts_before

    def _scenario_recovery(self, iterations):
        results = []
        for index in range(iterations):
            self._stop()
            start_ok, _ = self._run_goto(
                'collection_point', f'rec-start-{index}')
            if not start_ok:
                results.append({'ok': False})
                print(f'RECOVERY {index + 1}/{iterations}: START_FAILED')
                continue

            task_id = f'rec-{index}'
            self._send_goto('search_area', task_id)
            self._spin(2.0)
            obstacle = f'recovery_blocker_{index}'
            spawned = False
            try:
                self._spawn_blocker(obstacle)
                spawned = True
                self._spin(1.5)
            finally:
                if spawned:
                    self._delete_blocker(obstacle)
            ok = self._wait_arrival(task_id, 70.0)
            results.append({'ok': ok})
            print(
                f'RECOVERY {index + 1}/{iterations}: '
                f'{"ARRIVED" if ok else "FAILED"}')
        return results

    def run(self, iterations, output):
        self._stop()
        self._spin(0.5)

        l0 = self._scenario_l0(iterations)
        l1 = self._scenario_l1(iterations)
        static, contacts = self._scenario_static(iterations)
        recovery = self._scenario_recovery(iterations)

        def errors(rows):
            values = [
                row['goal_error_m'] for row in rows
                if row.get('goal_error_m') is not None]
            return max(values) if values else None

        summary = {
            'iterations': iterations,
            'l0': {
                'arrived': sum(1 for row in l0 if row['ok']),
                'total': iterations,
                'max_goal_error_m': errors(l0),
            },
            'l1': {
                'arrived': sum(1 for row in l1 if row['ok']),
                'total': iterations,
                'max_goal_error_m': errors(l1),
            },
            'static': {
                'arrived': sum(1 for row in static if row['ok']),
                'total': iterations,
                'contacts': contacts,
                'max_goal_error_m': errors(static),
            },
            'recovery': {
                'arrived': sum(1 for row in recovery if row['ok']),
                'total': iterations,
            },
            'peak_linear_mps': self._peak_linear,
        }

        minimum_recovery = math.ceil(0.8 * iterations)
        summary['passed'] = (
            summary['l0']['arrived'] == iterations
            and summary['l1']['arrived'] == iterations
            and summary['static']['arrived'] == iterations
            and contacts == 0
            and summary['recovery']['arrived'] >= minimum_recovery
            and self._peak_linear <= 0.31
        )

        with open(output, 'w', encoding='utf-8') as stream:
            json.dump(summary, stream, ensure_ascii=False, indent=2)

        print('--- summary ---')
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        print(f'result: {output}')
        return 0 if summary['passed'] else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--iterations', type=int, default=10)
    parser.add_argument('--places', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    rclpy.init()
    node = SimRegression(args.places)
    try:
        code = node.run(args.iterations, args.output)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
