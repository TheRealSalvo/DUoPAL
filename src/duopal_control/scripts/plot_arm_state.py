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
    p = argparse.ArgumentParser()
    p.add_argument('bag')
    p.add_argument('--topic', required=True)
    p.add_argument('--out', required=True, help='output prefix, e.g. phase2_joint_step')
    p.add_argument('--t0', type=float, default=None, help='start time [s] of the plot window')
    p.add_argument('--t1', type=float, default=None, help='end time [s] of the plot window')
    args = p.parse_args()

    msgs = read_bag(args.bag, args.topic)
    if not msgs:
        raise SystemExit('no messages on ' + args.topic)
    t = np.array([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec for m in msgs])
    t -= t[0]
    sel = np.ones_like(t, dtype=bool)
    if args.t0 is not None:
        sel &= t >= args.t0
    if args.t1 is not None:
        sel &= t <= args.t1
    t = t[sel]
    pick = [m for m, s in zip(msgs, sel) if s]
    q = np.array([m.q for m in pick])
    q_ref = np.array([m.q_ref for m in pick])
    tau = np.array([m.tau for m in pick])
    p_cur = np.array([[m.ee_pose.position.x, m.ee_pose.position.y, m.ee_pose.position.z]
                      for m in pick])
    p_ref = np.array([[m.ee_pose_ref.position.x, m.ee_pose_ref.position.y,
                       m.ee_pose_ref.position.z] for m in pick])
    ang = np.array([quat_error_deg(m.ee_pose.orientation, m.ee_pose_ref.orientation)
                    for m in pick])

    fig, axes = plt.subplots(7, 1, figsize=(9, 13), sharex=True)
    for i, ax in enumerate(axes):
        ax.plot(t, np.degrees(q_ref[:, i]), '--', label='ref')
        ax.plot(t, np.degrees(q[:, i]), label='measured')
        ax.set_ylabel(f'arm_{i + 1} [deg]')
    axes[0].legend(loc='upper right')
    axes[-1].set_xlabel('time [s]')
    fig.suptitle('Joint position vs reference')
    fig.tight_layout()
    fig.savefig(args.out + '_joints.png', dpi=110)

    fig, ax = plt.subplots(figsize=(9, 4))
    for i in range(7):
        ax.plot(t, tau[:, i], label=f'arm_{i + 1}')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('torque [Nm]')
    ax.legend(ncol=7, fontsize=7)
    ax.set_title(f'Commanded torque (clamp count at end: {pick[-1].clamp_count})')
    fig.tight_layout()
    fig.savefig(args.out + '_tau.png', dpi=110)

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for k, name in enumerate('xyz'):
        a1.plot(t, 100.0 * (p_ref[:, k] - p_cur[:, k]), label=f'e_{name}')
    a1.set_ylabel('position error [cm]')
    a1.legend()
    a2.plot(t, ang)
    a2.set_ylabel('orientation error [deg]')
    a2.set_xlabel('time [s]')
    fig.suptitle('End-effector error (reference - measured)')
    fig.tight_layout()
    fig.savefig(args.out + '_ee.png', dpi=110)


if __name__ == '__main__':
    main()
