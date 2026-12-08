from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped

from .constants import (
    ARRIVED,
    BLOCKED,
    FAILED,
    IDLE,
    NAVIGATING,
    OK,
    RECOVERING,
)
from .geometry import copy_pose, distance


@dataclass
class Snapshot:
    state: int
    task_id: str
    goal_desc: str
    remaining_m: float
    error_code: int
    pose: PoseStamped


class NavStateMachine:
    def __init__(self):
        self.state = IDLE
        self.task_id = ''
        self.goal_desc = ''
        self.remaining_m = 0.0
        self.error_code = OK
        self.target_pose = None
        self.valid_until = None
        self.tolerance_m = 0.0
        self.current_pose = PoseStamped()
        self.current_pose.header.frame_id = 'map'
        self.recovery_attempts = 0

    def can_accept_goal(self):
        return self.state in (IDLE, ARRIVED)

    def start(self, task_id, goal_desc, target_pose,
              valid_until, tolerance_m):
        self.state = NAVIGATING
        self.task_id = task_id
        self.goal_desc = goal_desc
        self.target_pose = target_pose
        self.valid_until = valid_until
        self.error_code = OK
        self.remaining_m = distance(
            self.current_pose.pose, target_pose.pose)
        self.tolerance_m = tolerance_m
        self.recovery_attempts = 0

    def update_pose(self, header, pose):
        self.current_pose.header = header
        self.current_pose.pose = pose

    def update_remaining(self, value):
        if self.state == NAVIGATING:
            self.remaining_m = float(value)

    def arrive(self):
        self.state = ARRIVED
        self.remaining_m = 0.0
        self.error_code = OK

    def block(self, error_code):
        self.state = BLOCKED
        self.error_code = error_code

    def recover(self, attempt):
        self.state = RECOVERING
        self.recovery_attempts = attempt

    def resume(self):
        self.state = NAVIGATING

    def fail(self, error_code):
        self.state = FAILED
        self.error_code = error_code
        self.remaining_m = 0.0

    def stop(self):
        self.state = IDLE
        self.task_id = ''
        self.goal_desc = ''
        self.remaining_m = 0.0
        self.error_code = OK
        self.target_pose = None
        self.valid_until = None
        self.tolerance_m = 0.0
        self.recovery_attempts = 0

    def is_expired(self, now):
        return (
            self.state in (NAVIGATING, RECOVERING)
            and self.valid_until is not None
            and now > self.valid_until
        )

    def snapshot(self, now):
        return Snapshot(
            state=self.state,
            task_id=self.task_id,
            goal_desc=self.goal_desc,
            remaining_m=self.remaining_m,
            error_code=self.error_code,
            pose=copy_pose(self.current_pose, now.to_msg()),
        )
