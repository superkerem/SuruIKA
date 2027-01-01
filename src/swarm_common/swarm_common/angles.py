import math


def wrap_angle(angle):
    return math.remainder(angle, math.tau)


def yaw_from_quaternion(quaternion):
    sine = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosine = 1.0 - 2.0 * (quaternion.y**2 + quaternion.z**2)
    return math.atan2(sine, cosine)


def to_body_frame(pose, point):
    dx, dy = point[0] - pose.x, point[1] - pose.y
    cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
    return cosine * dx + sine * dy, -sine * dx + cosine * dy
