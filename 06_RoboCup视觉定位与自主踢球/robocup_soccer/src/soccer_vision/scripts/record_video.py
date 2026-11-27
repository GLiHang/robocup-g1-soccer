#!/usr/bin/python3
"""从真实 ROS 相机话题保存待预测视频；只记录新帧。"""
import argparse
import time
import threading
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from soccer_vision.common import TOPICS, workspace, write_json


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera', choices=list(TOPICS), default='horizontal')
    p.add_argument('--seconds', type=float, default=20)
    p.add_argument('--output', default='media/predict.mp4')
    a = p.parse_args(rospy.myargv()[1:])
    if a.seconds <= 0:
        p.error('--seconds 必须为正')
    target = workspace()/a.output
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise SystemExit('文件已存在，请换 --output：' + str(target))
    rospy.init_node('soccer_record_video', anonymous=True)
    latest, lock = [None], threading.Lock()

    def callback(msg):
        with lock:
            latest[0] = (msg, time.monotonic())

    subscriber = rospy.Subscriber(TOPICS[a.camera], Image, callback, queue_size=1)
    bridge, writer, last_stamp, stamps = CvBridge(), None, None, []
    start = time.monotonic()
    first = None
    try:
        while not rospy.is_shutdown():
            time.sleep(0.01)
            with lock:
                received = latest[0]
            if first is None and time.monotonic()-start > 15:
                raise RuntimeError('15秒未收到图像；检查Gazebo是否暂停、相机是否开启')
            if first is not None and time.monotonic()-first >= a.seconds:
                break
            if received is None or received[0].header.stamp == last_stamp or time.monotonic()-received[1] > 0.5:
                continue
            msg = received[0]
            image = bridge.imgmsg_to_cv2(msg, 'bgr8')
            if writer is None:
                writer = cv2.VideoWriter(str(target), cv2.VideoWriter_fourcc(*'mp4v'), 10, (image.shape[1], image.shape[0]))
                if not writer.isOpened():
                    raise RuntimeError('无法创建MP4视频')
                first = time.monotonic()
            writer.write(image)
            stamps.append(msg.header.stamp.to_sec())
            last_stamp = msg.header.stamp
    finally:
        if writer:
            writer.release()
    write_json(target.with_suffix('.json'), dict(camera=a.camera, topic=TOPICS[a.camera], frames=len(stamps),
               encoding_fps=10, requested_wall_seconds=a.seconds, ros_frame_stamps=stamps))
    print('视频保存：%s，%d帧。仿真变慢时播放时长以实际新帧数/10为准。' % (target, len(stamps)))


if __name__ == '__main__':
    main()
