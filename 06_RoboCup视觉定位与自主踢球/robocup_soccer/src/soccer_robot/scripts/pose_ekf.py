#!/usr/bin/python3
import threading
import time
import numpy as np
import rospy
import tf
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool
from soccer_robot.geometry import rotation, wrap


def main():
    rospy.init_node('soccer_pose_ekf')
    state = np.array([rospy.get_param('/soccer/initial_x', -2.5), rospy.get_param('/soccer/initial_y', 0.),
                      rospy.get_param('/soccer/initial_yaw', 0.)], float)
    covariance = np.diag([.25, .25, .1])
    previous, last_vision = [None], [0.]
    lock = threading.RLock()
    pub = rospy.Publisher('/soccer/ekf/odom', Odometry, queue_size=1)
    ready = rospy.Publisher('/soccer/ekf/ready', Bool, queue_size=1)

    def seed(msg):
        nonlocal state, covariance
        with lock:
            q = msg.pose.pose.orientation
            state[:] = [msg.pose.pose.position.x, msg.pose.pose.position.y,
                        tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]]
            covariance = np.diag([.15, .15, .08])
            previous[0] = None
            last_vision[0] = 0.

    def vision(msg):
        nonlocal covariance, state
        q = msg.pose.pose.orientation
        z = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y,
                      tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]])
        R = np.diag(np.maximum([msg.pose.covariance[0], msg.pose.covariance[7], msg.pose.covariance[35]], [.0025, .0025, .0009]))
        with lock:
            innovation = z-state; innovation[2] = wrap(innovation[2])
            if innovation@np.linalg.solve(covariance+R, innovation) > 20:
                return
            K = covariance@np.linalg.inv(covariance+R)
            state += K@innovation; state[2] = wrap(state[2])
            I = np.eye(3)-K
            covariance = I@covariance@I.T+K@R@K.T
            last_vision[0] = time.monotonic()

    def odometry(msg):
        nonlocal state, covariance
        q = msg.pose.pose.orientation
        current = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y,
                            tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]])
        with lock:
            if previous[0] is not None:
                old, old_stamp = previous[0]
                dt = (msg.header.stamp-old_stamp).to_sec()
                if dt <= 0 or dt > .4:
                    previous[0] = (current, msg.header.stamp)
                    return
                delta = rotation(state[2]-old[2])@(current[:2]-old[:2])
                state[:2] += delta; state[2] = wrap(state[2]+wrap(current[2]-old[2]))
                J = np.eye(3); J[0, 2], J[1, 2] = -delta[1], delta[0]
                covariance = J@covariance@J.T+np.diag([.014, .014, .004])*dt
            previous[0] = (current, msg.header.stamp)
            output = Odometry()
            output.header = msg.header; output.header.frame_id = 'map'; output.child_frame_id = 'pelvis'
            output.pose.pose.position.x, output.pose.pose.position.y = state[:2]
            output.pose.pose.position.z = .75
            quat = tf.transformations.quaternion_from_euler(0, 0, state[2])
            output.pose.pose.orientation.x, output.pose.pose.orientation.y, output.pose.pose.orientation.z, output.pose.pose.orientation.w = quat
            output.twist = msg.twist
            for index, value in zip([0, 7, 35], np.diag(covariance)):
                output.pose.covariance[index] = value
            pub.publish(output)
            ready.publish(time.monotonic()-last_vision[0] < 1.1 and max(covariance[0, 0], covariance[1, 1]) < .25)

    subscribers = [rospy.Subscriber('/soccer/leg_odom', Odometry, odometry, queue_size=1),
                   rospy.Subscriber('/soccer/vision/pose', PoseWithCovarianceStamped, vision, queue_size=1),
                   rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, seed, queue_size=1)]
    rospy.spin()


if __name__ == '__main__':
    main()
