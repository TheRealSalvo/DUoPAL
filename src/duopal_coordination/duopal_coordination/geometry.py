import math

import numpy as np

from duopal_traffic.geometry import wrap, yaw_of


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform(p, q):
    t = np.eye(4)
    t[:3, :3] = quat_to_mat(*q)
    t[:3, 3] = p
    return t


def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def tf_matrix(tf):
    t, r = tf.transform.translation, tf.transform.rotation
    return transform([t.x, t.y, t.z], [r.x, r.y, r.z, r.w])


def roll_pitch_yaw(m):
    return (math.atan2(m[2, 1], m[2, 2]), math.asin(max(-1.0, min(1.0, -m[2, 0]))),
            math.atan2(m[1, 0], m[0, 0]))


def clip(value, limit):
    return max(-limit, min(limit, value))


def planar(pose):
    """(x, y, yaw) of a geometry_msgs pose."""
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def error_to(pose, target):
    """(dx, dy, dyaw) of target in the frame of pose; both (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - pose[2])


def pose_error(found, true, symmetric=False):
    """Position and heading error of two (x, y, yaw); symmetric: heading modulo 180 deg."""
    yaw = wrap(found[2] - true[2])
    if symmetric and abs(yaw) > math.pi / 2:
        yaw = wrap(yaw + math.pi)
    return {'position_cm': round(100 * math.hypot(found[0] - true[0], found[1] - true[1]), 2),
            'yaw_deg': round(math.degrees(yaw), 2)}


def mat_to_quat(m):
    t = np.trace(m)
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
        q[3] = (m[k, j] - m[j, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)
