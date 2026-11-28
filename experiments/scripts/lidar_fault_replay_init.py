#!/usr/bin/env python3
"""Initialise localization for a lidar_fault_replay.sh replay: wait for the
replayed /clock, then publish the AWSIM ground-truth pose at the bag start
on /initialpose (as RViz's 2D Pose Estimate would), twice, 2 s apart."""
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock

GT_TOPIC = '/awsim/ground_truth/localization/kinematic_state'


def first_truth(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=[GT_TOPIC]))
    _, data, _ = r.read_next()
    return deserialize_message(data, Odometry).pose.pose


def main():
    pose = first_truth(os.path.join(sys.argv[1], 'rosbag'))
    rclpy.init()
    node = rclpy.create_node('lidar_fault_replay_init', parameter_overrides=[])
    got = []
    node.create_subscription(Clock, '/clock', lambda m: got.append(m), 10)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    t_end = time.time() + 60
    while not got and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    for _ in range(2):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = got[-1].clock if got else node.get_clock().now().to_msg()
        m.pose.pose = pose
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = math.radians(2) ** 2
        pub.publish(m)
        t1 = time.time() + 2
        while time.time() < t1:
            rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
