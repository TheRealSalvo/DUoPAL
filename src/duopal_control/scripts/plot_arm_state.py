#!/usr/bin/env python3
import argparse

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402


def read_bag(path, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_type = get_message(types[topic])
    rows = []
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name == topic:
            rows.append(deserialize_message(data, msg_type))
    return rows


def quat_error_deg(a, b):
    dot = abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)
    return np.degrees(2.0 * np.arccos(min(1.0, dot)))


def main():
    p = argparse.ArgumentParser(description='Plot the state topic of the arm controller from a bag.')
    p.add_argument('bag')
    p.add_argument('--topic', required=True, action='append',
                   help='state topic; repeat to concatenate controllers in one plot')
    p.add_argument('--out', required=True, help='output PNG file')
    p.add_argument('--joints', default='1,2,3,4,5,6,7', help='joints to show, e.g. 2 or 1,2,3')
    p.add_argument('--t0', type=float, default=None, help='window start, absolute stamp [s]')
    p.add_argument('--t1', type=float, default=None, help='window end, absolute stamp [s]')
    args = p.parse_args()

    msgs = []
    for topic in args.topic:
        msgs += read_bag(args.bag, topic)
    if not msgs:
        raise SystemExit('no messages')
    msgs.sort(key=lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
    t = np.array([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec for m in msgs])
    sel = np.ones_like(t, dtype=bool)
    if args.t0 is not None:
        sel &= t >= args.t0
    if args.t1 is not None:
        sel &= t <= args.t1
    pick = [m for m, s in zip(msgs, sel) if s]
    t = t[sel]
    t = t - t[0]
    q = np.array([m.q for m in pick])
    q_ref = np.array([m.q_ref for m in pick])
    tau = np.array([m.tau for m in pick])
    p_cur = np.array([[m.ee_pose.position.x, m.ee_pose.position.y, m.ee_pose.position.z]
                      for m in pick])
    p_ref = np.array([[m.ee_pose_ref.position.x, m.ee_pose_ref.position.y,
                       m.ee_pose_ref.position.z] for m in pick])
    ang = np.array([quat_error_deg(m.ee_pose.orientation, m.ee_pose_ref.orientation)
                    for m in pick])
    joints = [int(j) for j in args.joints.split(',')]

    n = len(joints)
    fig, axes = plt.subplots(n + 3, 1, figsize=(9, 2.2 * (n + 3)), sharex=True)
    for ax, j in zip(axes[:n], joints):
        ax.plot(t, np.degrees(q_ref[:, j - 1]), '--', label='reference')
        ax.plot(t, np.degrees(q[:, j - 1]), label='measured')
        ax.set_ylabel(f'arm_{j} [deg]')
        ax.grid(alpha=0.3)
    axes[0].legend(loc='upper right')
    ax = axes[n]
    for i in range(7):
        ax.plot(t, tau[:, i], label=f'arm_{i + 1}')
    ax.set_ylabel('torque [Nm]')
    ax.legend(ncol=7, fontsize=6, loc='upper right')
    ax.grid(alpha=0.3)
    ax = axes[n + 1]
    for k, name in enumerate('xyz'):
        ax.plot(t, 100.0 * (p_ref[:, k] - p_cur[:, k]), label=f'e_{name}')
    ax.set_ylabel('EE pos. error [cm]')
    ax.legend(ncol=3, fontsize=7)
    ax.grid(alpha=0.3)
    axes[n + 2].plot(t, ang)
    axes[n + 2].set_ylabel('EE orient. error [deg]')
    axes[n + 2].set_xlabel('time [s]')
    axes[n + 2].grid(alpha=0.3)
    fig.suptitle(f'clamp count at end: {pick[-1].clamp_count}', fontsize=9)
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)


if __name__ == '__main__':
    main()
