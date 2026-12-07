import math

from geometry_msgs.msg import PoseStamped


def pose_is_finite(pose):
    values = [
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
        pose.pose.orientation.x, pose.pose.orientation.y,
        pose.pose.orientation.z, pose.pose.orientation.w,
    ]
    if not all(math.isfinite(value) for value in values):
        return False
    norm = (
        pose.pose.orientation.x ** 2 + pose.pose.orientation.y ** 2
        + pose.pose.orientation.z ** 2 + pose.pose.orientation.w ** 2
    )
    return norm > 1e-6


def pose_from_xy_yaw(x, y, yaw, stamp):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def copy_pose(pose, stamp):
    result = PoseStamped()
    result.header.frame_id = 'map'
    result.header.stamp = stamp
    result.pose = pose.pose
    return result


def distance(a, b):
    return math.hypot(
        a.position.x - b.position.x,
        a.position.y - b.position.y)


def yaw_from_quaternion(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z
               + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y
                     + orientation.z * orientation.z))


def angle_difference(target, current):
    return math.atan2(
        math.sin(target - current),
        math.cos(target - current))
