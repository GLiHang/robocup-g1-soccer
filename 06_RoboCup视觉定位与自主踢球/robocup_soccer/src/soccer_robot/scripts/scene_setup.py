#!/usr/bin/python3
import time
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState


def main():
    rospy.init_node('soccer_scene_setup')
    rospy.wait_for_service('/gazebo/set_model_state', timeout=45)
    service = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    model = ModelState(model_name='soccer_ball', reference_frame='world')
    model.pose.position.x = rospy.get_param('/soccer/ball_x', -.5)
    model.pose.position.y = rospy.get_param('/soccer/ball_y', .2)
    model.pose.position.z = .112
    model.pose.orientation.w = 1.
    for _ in range(50):
        result = service(model)
        if result.success:
            rospy.loginfo('足球初始位置设置完成：%.2f %.2f', model.pose.position.x, model.pose.position.y)
            return
        time.sleep(.1)
    raise RuntimeError(result.status_message)


if __name__ == '__main__':
    main()
