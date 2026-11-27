#!/usr/bin/python3
"""Foot kinematics + pelvis IMU, with no Gazebo pose subscription."""
import math
import time
import threading
import numpy as np
import rospy
import tf
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from soccer_robot.geometry import wrap, rotation


def main():
    rospy.init_node('soccer_leg_odometry')
    listener = tf.TransformListener()
    output = rospy.Publisher('/soccer/leg_odom', Odometry, queue_size=1)
    data, lock = [None], threading.Lock()

    def imu(msg):
        with lock:
            data[0] = (msg, time.monotonic())

    sub = rospy.Subscriber('/pelvis_imu', Imu, imu, queue_size=1)
    previous, xy, velocity, first_yaw = None, np.zeros(2), np.zeros(2), None
    while not rospy.is_shutdown():
        time.sleep(.02)
        with lock:
            current = data[0]
        if current is None or time.monotonic()-current[1] > .3:
            continue
        msg = current[0]
        stamp = msg.header.stamp
        q = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
        roll, pitch, yaw = tf.transformations.euler_from_quaternion(q)
        if first_yaw is None:
            first_yaw = yaw
        relative_yaw = wrap(yaw-first_yaw)
        try:
            feet = np.array([listener.lookupTransform('pelvis', name+'_ankle_roll_link', rospy.Time(0))[0]
                             for name in ['left', 'right']])
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            continue
        R = tf.transformations.euler_matrix(roll, pitch, relative_yaw)[:3, :3]
        leveled = feet@R.T
        if previous is not None:
            dt = (stamp-previous[0]).to_sec()
            if dt <= 0 or dt > .25:
                previous = (stamp, leveled, relative_yaw)
                continue
            support = (leveled[:, 2] <= leveled[:, 2].min()+.018) & (previous[1][:, 2] <= previous[1][:, 2].min()+.025)
            if not support.any():
                support[np.argmin(leveled[:, 2])] = True
            displacement = -np.median((leveled-previous[1])[support, :2], axis=0)
            measured = np.clip(displacement/dt, -.9, .9)
            alpha = dt/(.14+dt)
            velocity = (1-alpha)*velocity+alpha*measured
            xy += velocity*dt
        previous = (stamp, leveled, relative_yaw)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'leg_odom', 'pelvis'
        odom.pose.pose.position.x, odom.pose.pose.position.y = xy
        odom.pose.pose.position.z = .75
        quat = tf.transformations.quaternion_from_euler(0, 0, relative_yaw)
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = quat
        body = rotation(relative_yaw).T@velocity
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = body
        odom.twist.twist.angular.z = msg.angular_velocity.z
        odom.pose.covariance[0] = odom.pose.covariance[7] = .03
        odom.pose.covariance[35] = .01
        output.publish(odom)


if __name__ == '__main__':
    main()
