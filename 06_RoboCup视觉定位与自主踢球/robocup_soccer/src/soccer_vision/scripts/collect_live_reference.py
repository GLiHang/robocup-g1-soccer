#!/usr/bin/python3
"""采集实际步态图像，补充自身部件背景。不移动场景、不发送控制。"""
import argparse
import importlib.util
import json
import math
import threading
import time
from pathlib import Path
import cv2
from cv_bridge import CvBridge
import numpy as np
import rospy
import rospkg
import tf
from sensor_msgs.msg import Image, CameraInfo
from gazebo_msgs.srv import GetLinkState, GetModelState
from soccer_vision.common import workspace, safe_name, CLASSES, TOPICS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', default='gait_capture')
    parser.add_argument('--limit', type=int, default=60)
    parser.add_argument('--interval', type=float, default=.3)
    a = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('soccer_live_capture', anonymous=True)
    pkg = Path(rospkg.RosPack().get_path('soccer_vision'))
    spec = importlib.util.spec_from_file_location('projection', str(pkg/'scripts/collect_reference.py'))
    projection = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(projection)
    root = workspace()/'datasets/raw'/safe_name(a.session)
    root.mkdir(parents=True, exist_ok=False)
    for folder in ['images', 'labels']:
        (root/folder).mkdir()
    (root/'classes.txt').write_text('\n'.join(CLASSES)+'\n')
    geometry = json.loads((pkg/'config/scene_geometry.json').read_text())
    frames, infos, lock = {}, {}, threading.Lock()

    def image_cb(msg, cam):
        with lock:
            frames[cam] = (msg, time.monotonic())

    def info_cb(msg, cam):
        infos[cam] = msg

    subs = []
    for cam, topic in TOPICS.items():
        subs.extend([rospy.Subscriber(topic, Image, image_cb, callback_args=cam, queue_size=1),
                     rospy.Subscriber(topic.replace('image_raw', 'camera_info'), CameraInfo, info_cb, callback_args=cam, queue_size=1)])
    listener, bridge = tf.TransformListener(), CvBridge()
    get_link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
    get_model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    previous = {}

    def matrix(pose):
        m = tf.transformations.quaternion_matrix([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
        m[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
        return m

    with (root/'manifest.jsonl').open('w') as manifest:
        index, deadline = 0, time.monotonic()+30
        while not rospy.is_shutdown() and index < a.limit:
            time.sleep(.03)
            with lock:
                current = dict(frames)
            if len(current) < 2 or len(infos) < 2:
                if time.monotonic() > deadline:
                    raise RuntimeError('两路图像未就绪')
                continue
            if any(time.monotonic()-received > .4 or msg.header.stamp == previous.get(cam) for cam, (msg, received) in current.items()):
                continue
            base = matrix(get_link('g1_12dof_gazebo::pelvis', 'world').link_state.pose)
            field = matrix(get_model('soccer_field', 'world').pose)
            ball_pose = get_model('soccer_ball', 'world').pose.position
            ball = np.array([ball_pose.x, ball_pose.y, ball_pose.z])
            for cam, (msg, received) in current.items():
                frame = 'd435_'+cam+'_depth_optical_frame'
                listener.waitForTransform('pelvis', frame, rospy.Time(0), rospy.Duration(3))
                trans, quat = listener.lookupTransform('pelvis', frame, rospy.Time(0))
                camera = tf.transformations.quaternion_matrix(quat)
                camera[:3, 3] = trans
                transform = np.linalg.inv(base @ camera)
                objects = []
                for obj in geometry:
                    vertices = (field @ np.column_stack([obj['vertices'], np.ones(len(obj['vertices']))]).T).T[:, :3]
                    box = projection.projected_box(vertices, transform, infos[cam].K, msg.width, msg.height, obj['planar'])
                    if box:
                        objects.append([obj['class_id']]+box)
                sphere = [ball+.11*np.array([math.sin(phi)*math.cos(theta), math.sin(phi)*math.sin(theta), math.cos(phi)])
                          for phi in np.linspace(0, math.pi, 13) for theta in np.linspace(0, 2*math.pi, 24)]
                box = projection.projected_box(sphere, transform, infos[cam].K, msg.width, msg.height)
                if box:
                    objects.append([0]+box)
                name = '%05d_%s' % (index, cam)
                cv2.imwrite(str(root/'images'/(name+'.jpg')), bridge.imgmsg_to_cv2(msg, 'bgr8'))
                (root/'labels'/(name+'.txt')).write_text(''.join('%d %.7f %.7f %.7f %.7f\n' % tuple(v) for v in objects))
                manifest.write(json.dumps(dict(file=name+'.jpg', camera=cam, group=a.session,
                              source='live_gait_projection', stamp=msg.header.stamp.to_sec()))+'\n')
                previous[cam] = msg.header.stamp
            manifest.flush()
            index += 1
            rospy.loginfo('实际步态参考图 %d/%d', index, a.limit)
            time.sleep(a.interval)


if __name__ == '__main__':
    main()
