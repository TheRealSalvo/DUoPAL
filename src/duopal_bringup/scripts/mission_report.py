#!/usr/bin/env python3
"""Figures and success table of one mission, from its rosbag and its output folder."""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

from duopal_traffic.worlds import world_config

ROBOTS = ('tiago_1', 'tiago_2')
BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'
INK, MUTED, GRID, SHADE = '#0b0b0b', '#52514e', '#e4e3df', '#f1f0ec'
TRUTH = [f'/{ns}/ground_truth' for ns in ROBOTS]
TOPICS = TRUTH + ['/glass_panel/pose', '/panel_monitor/state', '/tiago_1/map']


def read_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = {topic: [] for topic in TOPICS}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic in data:
            data[topic].append(deserialize_message(raw, get_message(types[topic])))
    missing = [t for t in TOPICS if not data[t]]
    if missing:
        raise SystemExit(f'{path}: no messages on {", ".join(missing)}')
    return data


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def read_timeline(run):
    """Mission start [s, sim] and the states as (name, start, end)."""
    with open(os.path.join(run, 'timeline.csv')) as f:
        rows = list(csv.DictReader(f))
    start = max(float(r['sim_t']) - float(r['elapsed']) for r in rows if float(r['elapsed']) > 0)
    states = []
    for r in rows:
        if not states or r['state'] != states[-1][0]:
            states.append([r['state'], float(r['sim_t'])])
    ends = [s[1] for s in states[1:]] + [float(rows[-1]['sim_t'])]
    return start, [(name, t, end) for (name, t), end in zip(states, ends)]


def path_of(msgs):
    return np.array([[m.poses[0].position.x, m.poses[0].position.y] for m in msgs])


def style(ax):
    ax.spines[['top', 'right']].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=9)


def save(fig, out, name):
    fig.savefig(os.path.join(out, name), dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_trajectory(data, config, out):
    grid = data['/tiago_1/map'][-1]
    info = grid.info
    cells = np.array(grid.data, dtype=float).reshape(info.height, info.width)
    image = np.where(cells > 50, 0.55, np.where(cells < 0, 0.93, 1.0))
    x0, y0 = info.origin.position.x, info.origin.position.y
    extent = (x0, x0 + info.width * info.resolution, y0, y0 + info.height * info.resolution)
    fig, ax = plt.subplots(figsize=(10, 10 * info.height / info.width + 0.6))
    ax.imshow(image, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1)
    lines = [(path_of(data[TRUTH[0]]), BLUE, '-', 'tiago_1 (leader) base'),
             (path_of(data[TRUTH[1]]), ORANGE, '-', 'tiago_2 (follower) base'),
             (path_of(data['/glass_panel/pose']), AQUA, '--', 'panel centre')]
    for points, color, dash, label in lines:
        ax.plot(*points.T, dash, color=color, lw=2, label=label)
        ax.plot(*points[0], 'o', color=color, ms=9, mec='white', mew=2)
        ax.plot(*points[-1], 's', color=color, ms=9, mec='white', mew=2)
    for name, pose in config['stations'].items():
        ax.plot(pose[0], pose[1], 'X', color=INK, ms=10, mec='white', mew=1.5)
        ax.annotate(f'station {name.upper()}', pose[:2], (0, -22), textcoords='offset points',
                    ha='center', color=INK, fontsize=10, fontweight='bold')
    ax.plot([], [], 'o', color=MUTED, label='start')
    ax.plot([], [], 's', color=MUTED, label='end')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=5, frameon=False, fontsize=9)
    ax.set_title('Paths (ground truth)', color=INK, loc='left')
    ax.set_xlabel('x [m]', color=MUTED)
    ax.set_ylabel('y [m]', color=MUTED)
    style(ax)
    save(fig, out, 'trajectory.png')


def durations(states):
    total = {}
    for name, start, end in states:
        if name not in ('DONE', 'SAFE_STOP'):
            total[name] = total.get(name, 0.0) + end - start
    return {name: round(value, 1) for name, value in total.items()}


def plot_timeline(times, total, out):
    fig, ax = plt.subplots(figsize=(9, 0.5 * len(times) + 1.2))
    names = list(times)
    ax.barh(names, [times[n] for n in names], color=BLUE, height=0.6)
    for i, name in enumerate(names):
        ax.text(times[name], i, f'  {times[name]:.1f} s', va='center', color=INK, fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(0, 1.15 * max(times.values()))
    ax.set_xlabel('simulated time [s]', color=MUTED)
    ax.set_title(f'Time per mission state (mission after INIT: {total:.1f} s)',
                 color=INK, loc='left')
    ax.xaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    style(ax)
    save(fig, out, 'timeline.png')


def plot_fragility(data, start, states, limits, out):
    msgs = data['/panel_monitor/state']
    t = np.array([stamp(m) for m in msgs]) - start
    armed = np.array([m.armed for m in msgs])
    series = [(np.abs([m.f_int for m in msgs]), limits[0], '|F_int| [N]', 'N'),
              (np.degrees([m.tilt for m in msgs]), limits[1], 'panel tilt [deg]', 'deg')]
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5))
    end = max(e - start for _, _, e in states)
    for ax, (values, limit, label, unit) in zip(axes, series):
        for i, (name, t0, t1) in enumerate(s for s in states if s[2] > s[1] and s[2] > start):
            a, b = max(t0 - start, 0.0), t1 - start
            if i % 2 == 0:
                ax.axvspan(a, b, color=SHADE, lw=0)
            if ax is axes[0]:
                ax.text((a + b) / 2, 1.02, name, transform=ax.get_xaxis_transform(),
                        ha='center', color=MUTED, fontsize=8)
        ax.plot(t, np.where(armed, values, np.nan), color=BLUE, lw=1.2, label='panel carried')
        ax.plot(t, np.where(armed, np.nan, values), color='#b4b2ac', lw=1.0,
                label='monitor disarmed: not a panel load')
        if ax is axes[0]:
            ax.legend(loc='upper left', frameon=False, fontsize=9, bbox_to_anchor=(0.0, 0.94))
        ax.axhline(limit, ls='--', color=INK, lw=1.2)
        ax.text(end, limit, f'limit {limit:g} {unit}', ha='right', va='bottom', color=INK,
                fontsize=9)
        if armed.any():
            i = np.flatnonzero(armed)[np.argmax(values[armed])]
            ax.plot(t[i], values[i], 'o', color=BLUE, ms=8, mec='white', mew=2)
            ax.annotate(f'max while carried {values[i]:.2f} {unit}', (t[i], values[i]), (8, 14),
                        textcoords='offset points', color=INK, fontsize=9,
                        arrowprops={'arrowstyle': '-', 'color': MUTED})
        ax.set_ylim(0, 1.2 * max(limit, values.max()))
        ax.set_ylabel(label, color=MUTED)
        ax.yaxis.grid(True, color=GRID)
        ax.set_axisbelow(True)
        style(ax)
    axes[1].set_xlim(0, end)
    axes[1].set_xlabel('simulated time since mission start [s]', color=MUTED)
    fig.suptitle('Panel fragility', color=INK, x=0.125, ha='left')
    save(fig, out, 'fragility.png')


def text(value, limit):
    if isinstance(value, dict):
        return f'{value["position_cm"]:.2f} cm / {value["yaw_deg"]:.2f} deg'
    if value is None:
        return 'not measured'
    return f'{value:g}' if isinstance(value, float) else str(value)


LABELS = {'final_state': ('Final state', ''),
          'slot_error_tiago_1': ('Slot error, tiago_1', ''),
          'slot_error_tiago_2': ('Slot error, tiago_2', ''),
          'placement': ('Panel placement error on stand B', ''),
          'peak_f_int_N': ('Peak internal force, |F_int|', '< {} N'),
          'peak_tilt_deg': ('Peak panel tilt', '< {} deg'),
          'min_robot_clearance_m': ('Minimum robot-robot distance (footprints)', '>= {} m')}


UNITS = {'peak_f_int_N': ' N', 'peak_tilt_deg': ' deg', 'min_robot_clearance_m': ' m'}


def write_metrics(summary, times, out):
    rows = []
    for key, c in summary['criteria'].items():
        label, form = LABELS.get(key, (key, ''))
        limit = c['limit']
        if isinstance(limit, dict):
            limit = f'<= {limit["position_cm"]:g} cm / {limit["yaw_deg"]:g} deg'
        elif form:
            limit = form.format(f'{limit:g}')
        value = text(c['value'], c['limit'])
        if c['value'] is not None:
            value += UNITS.get(key, '')
        rows.append({'criterion': label, 'value': value,
                     'perceived': text(c['perceived'], None) if c.get('perceived') else '',
                     'limit': limit,
                     'result': {True: 'pass', False: 'FAIL', None: 'not evaluated'}[c['pass']]})
    run = {k: summary[k] for k in ('success', 'final_state', 'simulated_s', 'real_s', 'rtf')}
    with open(os.path.join(out, 'metrics.json'), 'w') as f:
        json.dump({**run, 'criteria': rows, 'time_per_state_s': times}, f, indent=1)
    lines = ['# Mission metrics', '',
             f'**Result: {"SUCCESS" if run["success"] else "FAILURE"}**. '
             f'{run["simulated_s"]} s simulated, {run["real_s"]} s real (RTF {run["rtf"]}).', '',
             'Errors and distances are from the simulator ground truth; "perceived" is what the '
             'robots measured themselves.', '',
             '| Criterion | Value | Perceived | Limit | Result |', '|---|---|---|---|---|']
    lines += [f'| {r["criterion"]} | {r["value"]} | {r["perceived"]} | {r["limit"]} | '
              f'{r["result"]} |'.replace('|F_int|', '\\|F_int\\|') for r in rows]
    lines += ['', '| Mission state | Simulated time [s] |', '|---|---|']
    lines += [f'| {name} | {value} |' for name, value in times.items()]
    with open(os.path.join(out, 'metrics.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', help='rosbag folder of the mission')
    parser.add_argument('run', help='output folder of the mission (launch argument out)')
    parser.add_argument('out', help='folder the report is written to')
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.run, 'summary.json')) as f:
        summary = json.load(f)
    data = read_bag(args.bag)
    start, states = read_timeline(args.run)
    config = world_config(data[TRUTH[0]][0].header.frame_id)
    times = durations(states)
    limits = [summary['criteria'][k]['limit'] for k in ('peak_f_int_N', 'peak_tilt_deg')]
    plot_trajectory(data, config, args.out)
    plot_timeline(times, summary['simulated_s'], args.out)
    plot_fragility(data, start, states, limits, args.out)
    write_metrics(summary, times, args.out)
    print(f'report written to {args.out}')


if __name__ == '__main__':
    main()
