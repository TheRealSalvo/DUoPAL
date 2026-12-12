import math

import numpy as np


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


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
