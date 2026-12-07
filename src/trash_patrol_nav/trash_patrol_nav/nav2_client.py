from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class Nav2Client:
    def __init__(self, node, on_feedback, on_result, on_rejected):
        self._on_feedback = on_feedback
        self._on_result = on_result
        self._on_rejected = on_rejected
        # 绝对名：节点已置于 /trash_patrol 命名空间，相对名会解析错位置
        self._client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self._goal_handle = None

    def send(self, pose):
        if not self._client.server_is_ready():
            return False

        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self._client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        future.add_done_callback(self._goal_response_cb)
        return True

    def cancel(self):
        if self._goal_handle is None:
            return
        self._goal_handle.cancel_goal_async()
        self._goal_handle = None

    def _goal_response_cb(self, future):
        try:
            goal_handle = future.result()
        except Exception:
            self._on_rejected()
            return

        if goal_handle is None or not goal_handle.accepted:
            self._on_rejected()
            return

        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._result_cb)

    def _feedback_cb(self, feedback_msg):
        self._on_feedback(
            float(feedback_msg.feedback.distance_remaining))

    def _result_cb(self, future):
        try:
            status = future.result().status
        except Exception:
            status = GoalStatus.STATUS_ABORTED
        self._goal_handle = None
        self._on_result(status)
