#!/usr/bin/env python3
"""Republish /imu/data with vectors rotated into base_link (z up, x fwd).

R_base_imu = diag(1, -1, -1)  (imu_link is NED, base_link is FLU).
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu


class Relay(Node):
    def __init__(self):
        super().__init__('imu_zup_relay')
        sensor_qos = QoSProfile(depth=100,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        out_qos = QoSProfile(depth=100,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Imu, '/imu/zup', out_qos)
        self.create_subscription(Imu, '/imu/data', self.cb, sensor_qos)

    def cb(self, m):
        out = Imu()
        out.header = m.header
        out.header.frame_id = 'base_link'
        out.linear_acceleration.x = m.linear_acceleration.x
        out.linear_acceleration.y = -m.linear_acceleration.y
        out.linear_acceleration.z = -m.linear_acceleration.z
        out.angular_velocity.x = m.angular_velocity.x
        out.angular_velocity.y = -m.angular_velocity.y
        out.angular_velocity.z = -m.angular_velocity.z
        # q_base = q_R * q_imu, q_R = 180 deg about x = (w,x,y,z)=(0,1,0,0).
        # (Not used by FAST-LIO, but keep it consistent.)
        out.orientation.x = -m.orientation.x
        out.orientation.y = m.orientation.w
        out.orientation.z = -m.orientation.z
        out.orientation.w = m.orientation.y
        out.linear_acceleration_covariance = m.linear_acceleration_covariance
        out.angular_velocity_covariance = m.angular_velocity_covariance
        out.orientation_covariance = m.orientation_covariance
        self.pub.publish(out)


def main():
    rclpy.init()
    n = Relay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
