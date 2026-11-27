#!/usr/bin/python3
"""两路实际 RGB 图像按时间或机器人位姿变化采样；不生成标注。"""
import argparse
import json
import math
import threading
import time
import cv2
import rospy
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import Image
from tf.transformations import euler_from_quaternion
from soccer_vision.common import workspace, safe_name, TOPICS, CLASSES


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', required=True)
    p.add_argument('--mode', choices=['time', 'motion'], default='motion')
    p.add_argument('--interval', type=float, default=1.0, help='最短采样间隔，墙钟秒')
    p.add_argument('--distance', type=float, default=0.3, help='motion 模式平移阈值，米')
    p.add_argument('--angle', type=float, default=15, help='motion 模式旋转阈值，度')
    p.add_argument('--limit', type=int, default=150, help='采样次数；一次保存两路相机')
    a = p.parse_args(rospy.myargv()[1:])
    if a.interval <= 0 or a.distance <= 0 or a.angle <= 0 or a.limit <= 0:
        p.error('所有采样参数必须大于零')
    root = workspace() / 'datasets/raw' / safe_name(a.session)
    root.mkdir(parents=True, exist_ok=False)
    for folder in ['images', 'labels']:
        (root / folder).mkdir()
    (root / 'classes.txt').write_text('\n'.join(CLASSES) + '\n')
    rospy.init_node('soccer_collect_images', anonymous=True)
    bridge = CvBridge()
    lock = threading.Lock()
    frames, pose = {}, [None]

    def on_image(msg, camera):
        with lock:
            frames[camera] = (msg, time.monotonic())

    def on_pose(msg):
        try:
            v = msg.pose[msg.name.index('g1_12dof_gazebo')]
        except ValueError:
            return
        yaw = euler_from_quaternion([v.orientation.x, v.orientation.y, v.orientation.z, v.orientation.w])[2]
        with lock:
            pose[0] = (v.position.x, v.position.y, yaw)

    subs = [rospy.Subscriber(topic, Image, on_image, callback_args=camera, queue_size=1)
            for camera, topic in TOPICS.items()]
    subs.append(rospy.Subscriber('/gazebo/model_states', ModelStates, on_pose, queue_size=1))
    count, last_time, last_pose = 0, -1e9, None
    previous = {}
    with (root / 'manifest.jsonl').open('w') as manifest:
        rospy.loginfo('采集目录 %s；移动时满足 %.2fm 或 %.1fdeg 保存；Ctrl+C 提前结束', root, a.distance, a.angle)
        while not rospy.is_shutdown() and count < a.limit:
            time.sleep(0.03)
            now = time.monotonic()
            with lock:
                current, current_pose = dict(frames), pose[0]
            if len(current) < 2 or now-last_time < a.interval:
                continue
            if any(now-received > 0.6 or msg.header.stamp == previous.get(cam) for cam, (msg, received) in current.items()):
                continue
            if abs((current['horizontal'][0].header.stamp-current['normal'][0].header.stamp).to_sec()) > 0.15:
                continue
            if a.mode == 'motion':
                if current_pose is None:
                    continue
                if last_pose is not None:
                    distance = math.hypot(current_pose[0]-last_pose[0], current_pose[1]-last_pose[1])
                    yaw = abs(math.atan2(math.sin(current_pose[2]-last_pose[2]), math.cos(current_pose[2]-last_pose[2])))
                    if distance < a.distance and yaw < math.radians(a.angle):
                        continue
            for camera, (msg, received) in current.items():
                name = '%s_%05d.jpg' % (camera, count)
                if not cv2.imwrite(str(root / 'images' / name), bridge.imgmsg_to_cv2(msg, 'bgr8')):
                    raise RuntimeError('图像保存失败')
                manifest.write(json.dumps(dict(file=name, camera=camera, stamp=msg.header.stamp.to_sec(),
                                               pose=current_pose, group=a.session)) + '\n')
                previous[camera] = msg.header.stamp
            manifest.flush()
            count += 1
            last_time, last_pose = now, current_pose
            rospy.loginfo('已保存 %d 组 / %d 张图像', count, count*2)


if __name__ == '__main__':
    main()
