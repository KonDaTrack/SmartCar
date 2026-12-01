#!/usr/bin/env python3
"""Record a nav_msgs/Odometry topic to TUM format (header stamp)."""
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Recorder(Node):
    def __init__(self, topic, path):
        super().__init__('odom_recorder')
        self.f = open(path, 'w')
        self.f.write('# timestamp x y z qx qy qz qw\n')
        self.create_subscription(Odometry, topic, self.cb, 100)

    def cb(self, m):
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.f.write('%.9f %.7f %.7f %.7f %.9f %.9f %.9f %.9f\n'
                     % (s, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.f.flush()

    def close(self):
        self.f.close()


def main():
    topic, path = sys.argv[1], sys.argv[2]
    rclpy.init()
    n = Recorder(topic, path)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.close()
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
