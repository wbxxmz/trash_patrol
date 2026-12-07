import rclpy
from rclpy.node import Node

from trash_patrol_interfaces.msg import ArmReady, GraspResult, NavArrived

SCENARIOS = {
    'ok': (0, 0, 0),
    'fail_retry0': (1, 1, 0),
    'fail_retry1': (1, 1, 1),
}


class ArmMock(Node):
    def __init__(self):
        super().__init__('arm_mock')

        self.declare_parameter('ready_delay_sec', 0.5)
        self.declare_parameter('grasp_delay_sec', 1.0)
        self.declare_parameter('publish_ready', True)
        self.declare_parameter('ready_reason', 0)
        self.declare_parameter('scenario', 'ok')

        self._ready_pub = self.create_publisher(
            ArmReady, '/trash_patrol/arm/ready', 10)
        self._grasp_pub = self.create_publisher(
            GraspResult, '/trash_patrol/arm/grasp_result', 10)

        self.create_subscription(
            NavArrived, '/trash_patrol/nav/arrived',
            self._arrived_cb, 10)

        self._pending = None
        self.create_timer(0.05, self._tick)
        self.get_logger().info('arm_mock 已启动')

    def _now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _arrived_cb(self, msg):
        now = self._now_sec()
        ready_delay = max(
            0.0, float(self.get_parameter('ready_delay_sec').value))
        grasp_delay = max(
            0.0, float(self.get_parameter('grasp_delay_sec').value))
        self._pending = {
            'task_id': msg.task_id,
            'ready_at': now + ready_delay,
            'grasp_at': now + ready_delay + grasp_delay,
            'ready_sent': False,
            'grasp_sent': False,
        }
        self.get_logger().info(
            f'收到 nav/arrived: task={msg.task_id} '
            f'ready_delay={ready_delay:.2f}s')

    def _tick(self):
        if self._pending is None:
            return

        now = self._now_sec()
        pending = self._pending

        if not pending['ready_sent'] and now >= pending['ready_at']:
            pending['ready_sent'] = True
            if bool(self.get_parameter('publish_ready').value):
                ready = ArmReady()
                ready.task_id = pending['task_id']
                ready.ready = True
                ready.reason = int(self.get_parameter('ready_reason').value)
                ready.stamp = self.get_clock().now().to_msg()
                self._ready_pub.publish(ready)
                self.get_logger().info(
                    f'发布 arm/ready: task={ready.task_id} ready=True')
            else:
                self.get_logger().warning(
                    'publish_ready=false，不发布 arm/ready')
                self._pending = None
                return

        if (pending['ready_sent'] and not pending['grasp_sent']
                and now >= pending['grasp_at']):
            scenario = str(self.get_parameter('scenario').value)
            result, failure_reason, retry_index = SCENARIOS.get(
                scenario, SCENARIOS['ok'])
            grasp = GraspResult()
            grasp.task_id = pending['task_id']
            grasp.result = result
            grasp.failure_reason = failure_reason
            grasp.retry_index = retry_index
            grasp.stamp = self.get_clock().now().to_msg()
            self._grasp_pub.publish(grasp)
            pending['grasp_sent'] = True
            self.get_logger().info(
                f'发布 arm/grasp_result: task={grasp.task_id} '
                f'scenario={scenario} result={result} '
                f'failure={failure_reason} retry={retry_index}')
            self._pending = None


def main(args=None):
    rclpy.init(args=args)
    node = ArmMock()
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
