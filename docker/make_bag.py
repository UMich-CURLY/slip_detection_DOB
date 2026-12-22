#!/usr/bin/env python3
"""Rebuild a rosbag (sensor_msgs/Imu, sensor_msgs/JointState) from the recorded filter inputs.

usage: make_bag.py <folder with wheel_imu.txt and wheel_vel_input.txt> <output.bag>
The logged IMU data are in the body frame, so the node's default IMU-to-body rotation is undone here.
The logged wheel velocity is the mean forward velocity: all four wheels get velocity / wheel radius.
"""
import sys

import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import Imu, JointState

WHEEL_RADIUS = 0.1651


def rotation(w, x, y, z):
    """Matrix of a quaternion as Eigen computes it (no normalisation)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    folder, out = sys.argv[1:3]
    imu = np.loadtxt(folder + "/wheel_imu.txt")
    vel = np.loadtxt(folder + "/wheel_vel_input.txt")
    to_imu = np.linalg.inv(rotation(0, 0.7071, -0.7071, 0))
    msgs = []
    for row in imu:
        m = Imu()
        m.header.stamp = rospy.Time.from_sec(row[0])
        w, a = to_imu @ row[1:4], to_imu @ row[4:7]
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a
        m.orientation.w = 1.0
        msgs.append((row[0], "/gx5_1/imu/data", m))
    for row in vel:
        m = JointState()
        m.header.stamp = rospy.Time.from_sec(row[0])
        m.name = ["front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"]
        m.position, m.effort = [0.0] * 4, [0.0] * 4
        m.velocity = [row[1] / WHEEL_RADIUS] * 4
        msgs.append((row[0], "/joint_states", m))
    msgs.sort(key=lambda x: x[0])
    with rosbag.Bag(out, "w") as bag:
        for _, topic, m in msgs:
            bag.write(topic, m, m.header.stamp)
    print("[bag] %s: %d IMU, %d wheel messages, %.1f s" % (out, len(imu), len(vel), msgs[-1][0] - msgs[0][0]))


if __name__ == "__main__":
    main()
