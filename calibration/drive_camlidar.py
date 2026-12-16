#!/usr/bin/env python3
"""Automate cam_lidar_calibration capture on a ROS1 bag playback."""
import sys
import time

import rospy
from cam_lidar_calibration.srv import Optimise
from actionlib import SimpleActionClient
from cam_lidar_calibration.msg import RunOptimiseAction

# Relative seconds from bag start. Board is absent before +10 s; first call
# captures the static background, then stable windows from the motion scan.
BACKGROUND_AT = 3.0
CAPTURE_AT = [24.6, 37.4, 50.4, 61.0, 70.7, 81.3, 89.3, 99.3, 110.9,
              113.3, 122.1, 133.1, 142.9, 155.3, 164.7, 176.9, 185.1,
              199.0, 212.4, 218.6]


def wait_sim():
    while rospy.Time.now().to_sec() < 1.0e9 and not rospy.is_shutdown():
        time.sleep(0.1)
    return rospy.Time.now().to_sec()


def main():
    rospy.init_node('cam_lidar_capture_driver')
    rospy.loginfo('waiting for /optimiser')
    rospy.wait_for_service('/optimiser')
    srv = rospy.ServiceProxy('/optimiser', Optimise)
    t0 = wait_sim()
    rospy.loginfo('bag clock started at %.3f', t0)

    target = t0 + BACKGROUND_AT
    while rospy.Time.now().to_sec() < target and not rospy.is_shutdown():
        rospy.sleep(0.05)
    rospy.loginfo('capturing background')
    res = srv(3)
    rospy.loginfo('background captured, samples=%d', res.samples)

    for i, rel in enumerate(CAPTURE_AT, 1):
        target = t0 + rel
        while rospy.Time.now().to_sec() < target and not rospy.is_shutdown():
            rospy.sleep(0.02)
        rospy.loginfo('capture %d at +%.1fs', i, rel)
        try:
            res = srv(1)
            rospy.loginfo('capture %d done, samples=%d', i, res.samples)
        except rospy.ServiceException as exc:
            rospy.logerr('capture %d failed: %s', i, exc)
        rospy.sleep(0.4)

    rospy.loginfo('captures finished; optimising')
    ac = SimpleActionClient('run_optimise', RunOptimiseAction)
    ac.wait_for_server()
    from cam_lidar_calibration.msg import RunOptimiseGoal
    ac.send_goal(RunOptimiseGoal())
    ac.wait_for_result(rospy.Duration(1800))
    rospy.loginfo('optimise state: %s', ac.get_state())


if __name__ == '__main__':
    main()
