#!/usr/bin/python3
"""自动采集：G1 相机图像与场景几何投影标签。"""
import argparse
import json
import math
import random
import threading
import time
import cv2
import numpy as np
import rospy
import tf
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState, GetLinkState
from sensor_msgs.msg import Image, CameraInfo
from soccer_vision.common import workspace, safe_name, TOPICS, CLASSES, write_json


def clip_polygon(points, axis, bound, larger):
    result = []
    for i, current in enumerate(points):
        previous = points[i-1]
        inside = lambda v: v[axis] >= bound if larger else v[axis] <= bound
        now, before = inside(current), inside(previous)
        if now != before:
            t = (bound-previous[axis])/(current[axis]-previous[axis])
            result.append(previous+t*(current-previous))
        if now:
            result.append(current)
    return result


def projected_box(vertices, transform, K, width, height, planar=False):
    points = (transform @ np.column_stack([vertices, np.ones(len(vertices))]).T).T[:, :3]
    if planar:
        points = clip_polygon(list(points), 2, .12, True)
    elif np.min(points[:, 2]) <= .12:
        return None
    if len(points) < 3:
        return None
    uv = np.array(points) @ np.array(K).reshape(3, 3).T
    uv = uv[:, :2]/uv[:, 2:3]
    if planar:
        for axis, bound, larger in [(0, 0, True), (0, width-1, False), (1, 0, True), (1, height-1, False)]:
            uv = clip_polygon(list(uv), axis, bound, larger)
            if len(uv) < 3:
                return None
        uv = np.array(uv)
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    lo, hi = np.maximum(lo, 0), np.minimum(hi, [width-1, height-1])
    wh = hi-lo
    if min(wh) < 5 or wh.prod() < 90:
        return None
    return [(lo[0]+hi[0])/2/width, (lo[1]+hi[1])/2/height, wh[0]/width, wh[1]/height]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', default='reference_capture')
    p.add_argument('--poses', type=int, default=180)
    p.add_argument('--seed', type=int, default=29)
    a = p.parse_args(rospy.myargv()[1:])
    rospy.init_node('soccer_collect_reference', anonymous=True)
    if 'base_static_joint' not in rospy.get_param('/robot_description', ''):
        raise SystemExit('仅允许 dataset_mode:=true 的固定机体场景，不能在行走时自动搬动模型。')
    root = workspace()/'datasets/raw'/safe_name(a.session)
    root.mkdir(parents=True, exist_ok=False)
    for folder in ['images', 'labels']:
        (root/folder).mkdir()
    (root/'classes.txt').write_text('\n'.join(CLASSES)+'\n')
    scene = json.loads((workspace()/'src/soccer_vision/config/scene_geometry.json').read_text())
    rng, frames, infos, lock = random.Random(a.seed), {}, {}, threading.Lock()
    bridge = CvBridge()

    def image_cb(msg, cam):
        with lock:
            frames[cam] = (msg, time.monotonic())

    def info_cb(msg, cam):
        infos[cam] = msg

    subs = []
    for cam, topic in TOPICS.items():
        subs += [rospy.Subscriber(topic, Image, image_cb, callback_args=cam, queue_size=1),
                 rospy.Subscriber(topic.replace('image_raw', 'camera_info'), CameraInfo, info_cb, callback_args=cam, queue_size=1)]
    listener = tf.TransformListener()
    rospy.wait_for_service('/gazebo/set_model_state', timeout=30)
    set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    get_link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)

    def move(name, x, y, z, yaw):
        state = ModelState(model_name=name, reference_frame='world')
        state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, z
        q = tf.transformations.quaternion_from_euler(0, 0, yaw)
        state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w = q
        response = set_state(state)
        if not response.success:
            raise RuntimeError(response.status_message)

    def restore():
        try:
            move('soccer_field', 0, 0, 0, 0)
            move('soccer_ball', -.5, .2, .11, 0)
        except Exception as exc:
            rospy.logwarn('恢复场景时服务已退出：%s', exc)

    rospy.on_shutdown(restore)

    deadline = time.monotonic()+30
    while (len(frames) < 2 or len(infos) < 2) and time.monotonic() < deadline:
        time.sleep(.1)
    if len(frames) < 2 or len(infos) < 2:
        raise RuntimeError('两路相机未就绪，请取消暂停')
    with (root/'manifest.jsonl').open('w') as manifest:
        for index in range(a.poses):
            # Keep the robot fixed. Move the entire field coordinate system to emulate
            # different robot positions/headings; this avoids resetting the gait controller.
            # Group all nearby views of the same sector together in dataset splitting.
            sector = index % 24
            virtual_x = -3.5 + (sector % 6)*1.35 + rng.uniform(-.22, .22)
            virtual_y = -1.7 + (sector // 6)*1.1 + rng.uniform(-.18, .18)
            heading = math.atan2(-virtual_y, (4.5 if sector % 2 == 0 else -4.5)-virtual_x) + rng.uniform(-.3, .3)
            c, s = math.cos(-heading), math.sin(-heading)
            # World = R(-heading)*(field - virtual_robot) + fixed_robot_xy.
            rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
            offset = np.array([-2.5, 0., 0.])-rotation @ np.array([virtual_x, virtual_y, 0.])
            move('soccer_field', offset[0], offset[1], 0, -heading)
            # Place the football near the virtual robot, visible in the tilted camera;
            # goal-facing headings provide far-range horizontal camera examples too.
            distance, lateral = rng.uniform(.7, 4.0), rng.uniform(-.8, .8)
            ball = np.array([-2.5+distance, lateral, .11])
            move('soccer_ball', *ball, rng.uniform(-math.pi, math.pi))
            shifted = time.monotonic()
            time.sleep(.35)
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                with lock:
                    current = dict(frames)
                if all(received > shifted+.2 for msg, received in current.values()):
                    break
                time.sleep(.03)
            else:
                raise RuntimeError('场景切换后没有新图像')
            pelvis = get_link('g1_12dof_gazebo::pelvis', 'world').link_state.pose
            base = tf.transformations.quaternion_matrix([pelvis.orientation.x, pelvis.orientation.y, pelvis.orientation.z, pelvis.orientation.w])
            base[:3, 3] = [pelvis.position.x, pelvis.position.y, pelvis.position.z]
            for cam, (msg, received) in current.items():
                info = infos[cam]
                listener.waitForTransform('pelvis', info.header.frame_id, rospy.Time(0), rospy.Duration(3))
                trans, quat = listener.lookupTransform('pelvis', info.header.frame_id, rospy.Time(0))
                camera = tf.transformations.quaternion_matrix(quat)
                camera[:3, 3] = trans
                transform = np.linalg.inv(base @ camera)
                # Gazebo's RGB renderer shares the depth link origin in this driver;
                # use its optical pose rather than the physical 15mm color offset.
                depth_frame = 'd435_'+cam+'_depth_optical_frame'
                trans, quat = listener.lookupTransform('pelvis', depth_frame, rospy.Time(0))
                camera = tf.transformations.quaternion_matrix(quat)
                camera[:3, 3] = trans
                transform = np.linalg.inv(base @ camera)
                objects = []
                for obj in scene:
                    vertices = np.array(obj['vertices']) @ rotation.T + offset
                    box = projected_box(vertices, transform, info.K, msg.width, msg.height, obj['planar'])
                    if box:
                        objects.append([obj['class_id']]+box)
                # Sphere silhouette approximated by dense surface sampling, not an oversized cube.
                sphere = [ball + .11*np.array([math.sin(phi)*math.cos(theta), math.sin(phi)*math.sin(theta), math.cos(phi)])
                          for phi in np.linspace(0, math.pi, 13) for theta in np.linspace(0, 2*math.pi, 24)]
                box = projected_box(sphere, transform, info.K, msg.width, msg.height)
                if box:
                    objects.append([0]+box)
                name = '%05d_%s' % (index, cam)
                image = bridge.imgmsg_to_cv2(msg, 'bgr8')
                cv2.imwrite(str(root/'images'/(name+'.jpg')), image)
                (root/'labels'/(name+'.txt')).write_text(''.join('%d %.7f %.7f %.7f %.7f\n' % tuple(v) for v in objects))
                manifest.write(json.dumps(dict(file=name+'.jpg', camera=cam, group='sector_%02d' % sector,
                                               source='geometry_projection', stamp=msg.header.stamp.to_sec(),
                                               virtual_pose=[virtual_x, virtual_y, heading], ball=ball.tolist()))+'\n')
            manifest.flush()
            rospy.loginfo('参考数据 %d/%d 位姿，共 %d 张', index+1, a.poses, 2*(index+1))
    move('soccer_field', 0, 0, 0, 0)
    move('soccer_ball', -.5, .2, .11, 0)
    write_json(root/'provenance.json', dict(type='Gazebo RGB frames, projected geometry labels; inspect with annotate.py', seed=a.seed, poses=a.poses))


if __name__ == '__main__':
    main()
