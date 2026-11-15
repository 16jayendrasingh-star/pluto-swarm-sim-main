"""Small ROS conversions. Import ROS only when called, allowing standalone tests."""

import math
import numpy as np


def seconds(msg_stamp):
    return float(msg_stamp.sec) + 1e-9 * float(msg_stamp.nanosec)


def to_stamp(sec):
    from builtin_interfaces.msg import Time

    ns = round(float(sec) * 1e9)
    sec_int, nsec = divmod(ns, 1_000_000_000)
    return Time(sec=int(sec_int), nanosec=int(nsec))


def odom_vectors(msg):
    if msg.header.frame_id != 'map' or msg.child_frame_id != 'map':
        raise ValueError('Odometry position and velocity must both be world ENU map frame')
    p = msg.pose.pose.position
    v = msg.twist.twist.linear
    diag_p = [msg.pose.covariance[i] for i in (0, 7, 14)]
    diag_v = [msg.twist.covariance[i] for i in (0, 7, 14)]
    if any(not math.isfinite(x) or x < 0 for x in diag_p + diag_v):
        raise ValueError('Invalid covariance')
    return (
        np.array([p.x, p.y, p.z], float),
        np.array([v.x, v.y, v.z], float),
        math.sqrt(max(diag_p)),
        math.sqrt(max(diag_v)),
    )
