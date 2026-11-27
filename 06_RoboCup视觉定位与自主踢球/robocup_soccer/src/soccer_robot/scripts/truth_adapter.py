#!/usr/bin/python3
import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped


def main():
    rospy.init_node('soccer_truth_adapter')
    robot_pub = rospy.Publisher('/soccer/truth/robot', Odometry, queue_size=1)
    ball_pub = rospy.Publisher('/soccer/truth/ball', PointStamped, queue_size=1)

    def callback(msg):
        try:
            index = msg.name.index('g1_12dof_gazebo')
            ball = msg.pose[msg.name.index('soccer_ball')]
        except ValueError:
            return
        stamp = rospy.Time.now()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'map', 'pelvis'
        odom.pose.pose = msg.pose[index]
        odom.twist.twist = msg.twist[index]
        robot_pub.publish(odom)
        point = PointStamped()
        point.header = odom.header
        point.point = ball.position
        ball_pub.publish(point)

    sub = rospy.Subscriber('/gazebo/model_states', ModelStates, callback, queue_size=1)
    rospy.spin()


if __name__ == '__main__':
    main()
