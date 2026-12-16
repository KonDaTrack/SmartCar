#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Real-time monitor for the SmartCar fixed-route "stops at one place" issue.

ROS 1 (Melodic). Python 2.7 and 3.x compatible. It does not replace a rosbag;
it annotates what happened at the moment the car stopped:

  * /ndt/current_pose frame-to-frame jumps (the trigger used by
    current_pose_monitor, default dist_threshold = 0.5 m)
  * pose stream gaps (NDT stall, CPU starvation, lidar dropout)
  * /UserCmd changes (0 = pause, 1 = run) and /TriggerMonitor
  * obstacle / state topics as they publish, with a one-line summary

Outputs (under --out-dir):
  pose.csv    wall,ros_time,x,y,yaw,dt,step_dist,step_yaw,speed
  events.csv  wall,ros_time,event,detail
  watch.csv   wall,ros_time,topic,summary
  status.csv  wall,pose_hz,x,y,yaw,last_cmd
"""

from __future__ import print_function, division

import argparse
import csv
import math
import os
import re
import sys
import threading
import time
from collections import deque

import rospy
from roslib.message import get_message_class

try:
    string_types = (str, unicode)  # noqa: F821  (Python 2)
except NameError:
    string_types = (str,)


# --------------------------------------------------------------------------
# CSV helpers
# --------------------------------------------------------------------------
def _open_csv(path):
    if sys.version_info[0] >= 3:
        return open(path, 'w', newline='')
    return open(path, 'wb')


def _csv_value(value):
    # csv + binary file handles in Python 2 need byte strings.
    if sys.version_info[0] < 3 and isinstance(value, unicode):  # noqa: F821
        return value.encode('utf-8')
    return value


class CsvFile(object):
    def __init__(self, path, header):
        self.path = path
        self.fh = _open_csv(path)
        self.writer = csv.writer(self.fh)
        self.writer.writerow(header)
        self.fh.flush()

    def row(self, values):
        self.writer.writerow([_csv_value(value) for value in values])

    def flush(self):
        try:
            self.fh.flush()
        except Exception:
            pass

    def close(self):
        try:
            self.fh.flush()
            self.fh.close()
        except Exception:
            pass


# --------------------------------------------------------------------------
# Small ROS helpers
# --------------------------------------------------------------------------
def published_topics():
    try:
        pairs = rospy.get_published_topics()
    except Exception:
        return []
    seen = {}
    for topic, msg_type in pairs:
        seen[topic] = msg_type
    return sorted(seen.items())


def discover_type(topic):
    for name, msg_type in published_topics():
        if name == topic:
            return msg_type
    return None


def message_class(msg_type):
    if not msg_type:
        return None
    try:
        return get_message_class(msg_type)
    except Exception:
        return None


def message_stamp(msg, fallback):
    header = getattr(msg, 'header', None)
    if header is not None:
        try:
            stamp = header.stamp.to_sec()
            if stamp > 0.0:
                return stamp
        except Exception:
            pass
    return fallback


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def pose_from_msg(msg):
    """Return (x, y, yaw) for PoseStamped / PoseWithCovarianceStamped / Pose.

    Returns None if the message does not look like a pose.
    """
    pose = getattr(msg, 'pose', None)
    if pose is not None and hasattr(pose, 'pose'):
        pose = pose.pose  # PoseWithCovarianceStamped
    if pose is None or not hasattr(pose, 'position'):
        return None
    position = pose.position
    orientation = getattr(pose, 'orientation', None)
    if orientation is None:
        return (position.x, position.y, 0.0)
    qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w
    yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                     1.0 - 2.0 * (qy * qy + qz * qz))
    return (position.x, position.y, yaw)


def summarize_message(msg):
    """One short line describing an arbitrary ROS message."""
    if hasattr(msg, 'data'):
        data = msg.data
        if isinstance(data, string_types) or isinstance(data, (bool, int, float)):
            return 'data=%s' % (data,)
        try:
            return 'data[%d]=%s' % (len(data), list(data[:5]))
        except Exception:
            pass

    for field in ('obstacles', 'detections', 'objects', 'clusters', 'boxes',
                  'points', 'ranges'):
        value = getattr(msg, field, None)
        if value is not None and hasattr(value, '__len__'):
            return '%s=%d' % (field, len(value))

    parts = []
    for slot in getattr(msg, '__slots__', []):
        if slot == 'header':
            continue
        value = getattr(msg, slot, None)
        if isinstance(value, (bool, int, float)):
            parts.append('%s=%s' % (slot, value))
        elif isinstance(value, string_types):
            parts.append('%s=%s' % (slot, value))
        if len(parts) >= 8:
            break
    return ' '.join(parts) if parts else type(msg).__name__


# --------------------------------------------------------------------------
# Monitor
# --------------------------------------------------------------------------
class Monitor(object):
    def __init__(self, args):
        self.args = args
        self.pose = CsvFile(os.path.join(args.out_dir, 'pose.csv'),
                            ['wall_time', 'ros_time', 'x', 'y', 'yaw',
                             'dt', 'step_dist', 'step_yaw', 'speed'])
        self.events = CsvFile(os.path.join(args.out_dir, 'events.csv'),
                              ['wall_time', 'ros_time', 'event', 'detail'])
        self.watch = CsvFile(os.path.join(args.out_dir, 'watch.csv'),
                             ['wall_time', 'ros_time', 'topic', 'summary'])
        self.status = CsvFile(os.path.join(args.out_dir, 'status.csv'),
                              ['wall_time', 'pose_hz', 'x', 'y', 'yaw',
                               'last_cmd'])

        self.start = time.time()
        self.last_status = self.start
        self.last_status_count = 0
        self.count = 0
        self.last_stamp = None
        self.last_x = None
        self.last_y = None
        self.last_yaw = None
        self.last_cmd = None
        self.last_trigger = None
        self.first_pose_logged = False
        self.parse_fail_count = 0
        self.interval_max_step = 0.0
        self.recent = deque(maxlen=400)
        self.subs = {}
        self.sub_lock = threading.Lock()
        self.watch_seen = set()
        self.shutdown = False

    # -- logging -----------------------------------------------------------
    def event(self, name, detail=''):
        wall = time.time()
        try:
            rost = rospy.Time.now().to_sec()
        except Exception:
            rost = wall
        self.events.row([round(wall, 3), round(rost, 3), name, detail])
        self.events.flush()
        print('[%s] %-20s %s' % (time.strftime('%H:%M:%S'), name, detail))
        sys.stdout.flush()

    # -- subscriptions -----------------------------------------------------
    def subscribe_when_ready(self, topic, callback, queue_size=50):
        def run():
            while not rospy.is_shutdown() and not self.shutdown:
                with self.sub_lock:
                    if topic in self.subs:
                        return
                msg_type = discover_type(topic)
                cls = message_class(msg_type)
                if cls is not None:
                    try:
                        sub = rospy.Subscriber(topic, cls, callback,
                                               queue_size=queue_size)
                        with self.sub_lock:
                            self.subs[topic] = sub
                        self.event('SUBSCRIBED', '%s (%s)' % (topic, msg_type))
                        return
                    except Exception as exc:
                        self.event('SUBSCRIBE_FAIL', '%s: %s' % (topic, exc))
                time.sleep(1.0)

        thread = threading.Thread(target=run)
        thread.daemon = True
        thread.start()

    def watch_loop(self):
        pattern = re.compile(self.args.watch_regex, re.IGNORECASE)
        skip_types = ('sensor_msgs/Image', 'sensor_msgs/CompressedImage',
                      'sensor_msgs/PointCloud', 'sensor_msgs/PointCloud2',
                      'sensor_msgs/LaserScan', 'nav_msgs/OccupancyGrid',
                      'tf2_msgs/TFMessage')
        skip_topics = (self.args.pose_topic, self.args.user_cmd_topic,
                       self.args.trigger_topic, '/rosout', '/rosout_agg',
                       '/tf', '/tf_static')
        while not rospy.is_shutdown() and not self.shutdown:
            for topic, msg_type in published_topics():
                if topic in self.watch_seen or topic in skip_topics:
                    continue
                if not pattern.search(topic):
                    continue
                if msg_type in skip_types:
                    continue
                self.watch_seen.add(topic)
                self.subscribe_when_ready(topic, self.make_watch_callback(topic),
                                          queue_size=30)
            time.sleep(3.0)

    def make_watch_callback(self, topic):
        def callback(msg):
            wall = time.time()
            stamp = message_stamp(msg, rospy.Time.now().to_sec())
            summary = summarize_message(msg)
            self.watch.row([round(wall, 3), round(stamp, 3), topic, summary])
        return callback

    # -- callbacks ---------------------------------------------------------
    def pose_callback(self, msg):
        wall = time.time()
        now = rospy.Time.now().to_sec()
        stamp = message_stamp(msg, now)
        values = pose_from_msg(msg)
        if values is None:
            self.parse_fail_count += 1
            if self.parse_fail_count <= 5 or self.parse_fail_count % 100 == 0:
                self.event('POSE_PARSE_FAIL', '%s (count=%d)'
                           % (type(msg).__name__, self.parse_fail_count))
            return
        x, y, yaw = values
        self.count += 1

        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if dt < 0.0:
                dt = 0.0
            step_dist = math.hypot(x - self.last_x, y - self.last_y)
            step_yaw = normalize_angle(yaw - self.last_yaw)
            speed = step_dist / dt if dt > 1e-3 else 0.0

            self.pose.row([round(wall, 3), round(stamp, 3),
                           round(x, 4), round(y, 4), round(yaw, 5),
                           round(dt, 4), round(step_dist, 4),
                           round(step_yaw, 5), round(speed, 3)])
            self.recent.append((stamp, step_dist, step_yaw, dt))
            if step_dist > self.interval_max_step:
                self.interval_max_step = step_dist

            if dt > self.args.gap:
                self.event('POSE_GAP', 'dt=%.3f s' % dt)
            if step_dist > self.args.threshold:
                self.event('POSE_JUMP',
                           'dist=%.3f m dx=%.3f dy=%.3f dyaw=%.1f deg dt=%.3f s'
                           % (step_dist, x - self.last_x, y - self.last_y,
                              math.degrees(step_yaw), dt))
            if abs(step_yaw) > self.args.yaw_threshold:
                self.event('POSE_YAW_JUMP',
                           'dyaw=%.1f deg dist=%.3f m dt=%.3f s'
                           % (math.degrees(step_yaw), step_dist, dt))
        else:
            self.event('POSE_LOCKED', 'x=%.3f y=%.3f yaw=%.1f deg'
                       % (x, y, math.degrees(yaw)))

        self.last_stamp = stamp
        self.last_x = x
        self.last_y = y
        self.last_yaw = yaw

    def user_cmd_callback(self, msg):
        value = getattr(msg, 'data', None)
        if value == self.last_cmd:
            return
        self.event('USER_CMD', 'data=%s' % (value,))
        if value == 0:
            self.event('USER_CMD_PAUSE', self.recent_summary())
        self.last_cmd = value

    def trigger_callback(self, msg):
        value = getattr(msg, 'data', None)
        if value == self.last_trigger:
            return
        self.event('TRIGGER_MONITOR', 'data=%s' % (value,))
        self.last_trigger = value

    def recent_summary(self, seconds=2.0):
        try:
            now = rospy.Time.now().to_sec()
        except Exception:
            now = time.time()
        items = [item for item in self.recent if now - item[0] <= seconds]
        if not items:
            return 'no pose samples in the last %.0f s' % seconds
        worst = max(items, key=lambda item: item[1])
        gaps = [item[3] for item in items if item[3] > self.args.gap]
        return ('last %.0fs: n=%d max_step=%.3f m (dyaw=%.1f deg dt=%.3f s) '
                'gaps=%d last=(%.2f, %.2f, %.1f deg)'
                % (seconds, len(items), worst[1], math.degrees(worst[2]),
                   worst[3], len(gaps), self.last_x, self.last_y,
                   math.degrees(self.last_yaw)))

    # -- periodic status ---------------------------------------------------
    def status_callback(self, _event):
        now = time.time()
        elapsed = now - self.last_status
        if elapsed <= 0.0:
            return
        pose_hz = (self.count - self.last_status_count) / elapsed
        self.status.row([round(now, 3), round(pose_hz, 2),
                         None if self.last_x is None else round(self.last_x, 4),
                         None if self.last_y is None else round(self.last_y, 4),
                         None if self.last_yaw is None else round(self.last_yaw, 5),
                         self.last_cmd])
        self.status.flush()
        self.pose.flush()
        self.watch.flush()
        print('[%s] pose=%.1f Hz last=(%s, %s) cmd=%s max_step_in_%.0fs=%.3f m'
              % (time.strftime('%H:%M:%S'), pose_hz,
                 'n/a' if self.last_x is None else '%.2f' % self.last_x,
                 'n/a' if self.last_y is None else '%.2f' % self.last_y,
                 self.last_cmd, elapsed, self.interval_max_step))
        sys.stdout.flush()
        self.last_status = now
        self.last_status_count = self.count
        self.interval_max_step = 0.0

    # -- run ---------------------------------------------------------------
    def run(self):
        self.event('MONITOR_START',
                   'pose=%s user_cmd=%s threshold=%.2f m gap=%.2f s'
                   % (self.args.pose_topic, self.args.user_cmd_topic,
                      self.args.threshold, self.args.gap))
        self.subscribe_when_ready(self.args.pose_topic, self.pose_callback)
        self.subscribe_when_ready(self.args.user_cmd_topic,
                                  self.user_cmd_callback)
        self.subscribe_when_ready(self.args.trigger_topic,
                                  self.trigger_callback)
        watcher = threading.Thread(target=self.watch_loop)
        watcher.daemon = True
        watcher.start()

        timer = rospy.Timer(rospy.Duration(10.0), self.status_callback)
        while not rospy.is_shutdown() and not self.shutdown:
            if self.args.duration > 0 and time.time() - self.start >= self.args.duration:
                break
            time.sleep(0.2)

        timer.shutdown()
        self.cleanup()

    def cleanup(self):
        self.shutdown = True
        self.pose.close()
        self.events.close()
        self.watch.close()
        self.status.close()


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose-topic', default='/ndt/current_pose')
    parser.add_argument('--user-cmd-topic', default='/UserCmd')
    parser.add_argument('--trigger-topic', default='/TriggerMonitor')
    parser.add_argument('--out-dir', required=True)
    parser.add_argument('--threshold', type=float, default=0.5,
                        help='pose jump warning distance in m (current_pose_monitor default 0.5)')
    parser.add_argument('--yaw-threshold', type=float, default=0.52,
                        help='pose jump warning yaw change in rad (default 30 deg)')
    parser.add_argument('--gap', type=float, default=1.0,
                        help='pose stream gap warning in s')
    parser.add_argument('--watch-regex',
                        default='obstacle|cluster|ultrasonic|state|decision|stop|ground_filter|detection')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='stop after N seconds (0 = run until Ctrl-C)')
    return parser.parse_args(argv)


def main(argv):
    args = parse_args(argv)
    if not os.path.isdir(args.out_dir):
        os.makedirs(args.out_dir)
    rospy.init_node('nav_repro_monitor', anonymous=True)
    Monitor(args).run()


if __name__ == '__main__':
    main(sys.argv[1:])
