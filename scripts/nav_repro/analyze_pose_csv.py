#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Summarize pose.csv / events.csv produced by monitor.py.

Usage:
    python analyze_pose_csv.py <run_dir_or_pose.csv> [--threshold 0.5]

Prints duration, pose rate, stream gaps, pose jumps and the relationship
between pose jumps and /UserCmd pause events. Python 2.7/3.x compatible.
"""

from __future__ import print_function, division

import argparse
import csv
import math
import os
import sys


def read_csv(path):
    rows = []
    if not os.path.isfile(path):
        return rows
    if sys.version_info[0] < 3:
        handle = open(path, 'rb')
    else:
        handle = open(path, 'r', newline='')
    try:
        reader = csv.DictReader(handle)
        for row in reader:
            rows.append(row)
    finally:
        handle.close()
    return rows


def as_float(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def percentile(values, fraction):
    if not values:
        return 0.0
    ordered = sorted(values)
    index = int(round((len(ordered) - 1) * fraction))
    return ordered[index]


def resolve_paths(target):
    if os.path.isdir(target):
        return (os.path.join(target, 'csv', 'pose.csv'),
                os.path.join(target, 'csv', 'events.csv'))
    return target, os.path.join(os.path.dirname(target), 'events.csv')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', help='run directory or pose.csv')
    parser.add_argument('--threshold', type=float, default=0.5)
    args = parser.parse_args(argv)

    pose_path, events_path = resolve_paths(args.target)
    pose = read_csv(pose_path)
    events = read_csv(events_path)

    print('pose csv : %s (%d rows)' % (pose_path, len(pose)))
    print('events   : %s (%d rows)' % (events_path, len(events)))
    if not pose:
        print('No pose samples recorded.')
        return 1

    stamps = [as_float(row.get('ros_time')) for row in pose]
    durations = [as_float(row.get('dt')) for row in pose]
    steps = [as_float(row.get('step_dist')) for row in pose]
    yaws = [abs(as_float(row.get('step_yaw'))) for row in pose]
    duration = max(stamps) - min(stamps)
    count = len(pose)

    print('')
    print('Duration       : %.1f s' % duration)
    print('Pose samples   : %d (mean %.2f Hz)' % (count, count / duration if duration > 0 else 0.0))
    print('dt             : median %.3f s, p95 %.3f s, max %.3f s'
          % (percentile(durations, 0.5), percentile(durations, 0.95), max(durations)))
    print('step distance  : p95 %.3f m, max %.3f m'
          % (percentile(steps, 0.95), max(steps)))
    print('step yaw       : p95 %.1f deg, max %.1f deg'
          % (math.degrees(percentile(yaws, 0.95)), math.degrees(max(yaws))))

    gaps = [(stamps[i], durations[i]) for i in range(count) if durations[i] > 1.0]
    print('stream gaps    : %d > 1.0 s' % len(gaps))
    for stamp, dt in gaps[:10]:
        print('  gap at ros_time %.3f: %.2f s' % (stamp, dt))

    jumps = []
    for index in range(1, count):
        dist = steps[index]
        if dist > args.threshold:
            jumps.append((stamps[index], dist,
                          as_float(pose[index].get('x')) - as_float(pose[index - 1].get('x')),
                          as_float(pose[index].get('y')) - as_float(pose[index - 1].get('y')),
                          durations[index]))
    print('pose jumps     : %d over %.2f m' % (len(jumps), args.threshold))
    for stamp, dist, dx, dy, dt in sorted(jumps, key=lambda item: -item[1])[:10]:
        print('  %.3f s: %.3f m (dx %.3f, dy %.3f, dt %.3f)' % (stamp, dist, dx, dy, dt))

    pauses = [row for row in events if row.get('event') in ('USER_CMD_PAUSE', 'USER_CMD')
              and row.get('detail', '').strip() in ('data=0', 'data=0.0')]
    jump_times = [item[0] for item in jumps]
    print('UserCmd pauses : %d' % len(pauses))
    for row in pauses[:10]:
        stamp = as_float(row.get('ros_time'))
        nearby = [time for time in jump_times if 0.0 <= stamp - time <= 2.0]
        print('  pause at %.3f: nearest pose jump within 2 s: %s'
              % (stamp, ('%.3f s (%.3f m)' % (nearby[-1], dict(
                  (item[0], item[1]) for item in jumps)[nearby[-1]]))
                 if nearby else 'none'))

    other_events = {}
    for row in events:
        name = row.get('event', '')
        other_events[name] = other_events.get(name, 0) + 1
    print('event counts   : %s' % ', '.join('%s=%d' % item for item in sorted(other_events.items())))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
