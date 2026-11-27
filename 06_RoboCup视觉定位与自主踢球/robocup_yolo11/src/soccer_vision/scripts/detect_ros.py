#!/usr/bin/python3
"""实际 YOLO11 推理：ROS/cv_bridge 与 PyTorch 分进程，避免 Python/NumPy ABI 冲突。"""
import base64
import json
import os
import queue
import subprocess
import threading
import time
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String
from soccer_vision.common import TOPICS, workspace, CLASSES


def main():
    rospy.init_node('soccer_yolo11')
    root = workspace()
    weights = str(root / rospy.get_param('~weights', 'training/weights/reference_best.pt'))
    python = root/'.venv/bin/python'
    if not python.exists():
        raise RuntimeError('未配置训练环境，请运行 rosrun soccer_training setup_environment.py')
    if not os.path.isfile(weights):
        raise RuntimeError('权重不存在，请先训练：' + weights)
    env = os.environ.copy()
    env.pop('PYTHONPATH', None)
    child = subprocess.Popen([str(python), str(root/'training/yolo11_worker.py'), 'serve', '--weights', weights,
                              '--device', rospy.get_param('~device', 'auto'), '--confidence', str(rospy.get_param('~confidence', .35))],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1, env=env)
    bridge, latest, lock = CvBridge(), {}, threading.Lock()
    pubs = {cam: rospy.Publisher('/soccer_vision/'+cam+'/annotated', Image, queue_size=1) for cam in TOPICS}
    detections = rospy.Publisher('/soccer_vision/detections', String, queue_size=1)
    status = rospy.Publisher('/soccer_vision/status', String, queue_size=1, latch=True)

    def callback(msg, cam):
        with lock:
            latest[cam] = (msg, time.monotonic())

    subs = [rospy.Subscriber(topic, Image, callback, callback_args=cam, queue_size=1) for cam, topic in TOPICS.items()]

    def cleanup():
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()

    rospy.on_shutdown(cleanup)
    status.publish('LOADING_MODEL')
    # Drain startup response in a thread so a failed model load cannot block forever.
    ready, errors = threading.Event(), []

    def read_ready():
        try:
            value = json.loads(child.stdout.readline())
            if value.get('ready') is not True or value.get('names') != CLASSES:
                raise RuntimeError('权重类别必须是 ball, goal, field_marking: ' + str(value))
        except Exception as exc:
            errors.append(str(exc))
        finally:
            ready.set()

    threading.Thread(target=read_ready, daemon=True).start()
    if not ready.wait(60) or errors:
        cleanup()
        raise RuntimeError('模型加载失败：' + str(errors))
    status.publish('READY')
    replies = queue.Queue(maxsize=2)

    def read_responses():
        try:
            for line in child.stdout:
                replies.put(json.loads(line), timeout=5)
        except Exception as exc:
            rospy.logerr('YOLO worker: %s', exc)
        finally:
            try:
                replies.put(None, timeout=1)
            except queue.Full:
                pass

    threading.Thread(target=read_responses, daemon=True).start()
    previous = {}
    try:
        while not rospy.is_shutdown():
            processed = False
            for cam in TOPICS:
                with lock:
                    current = latest.get(cam)
                if current is None:
                    continue
                msg, received = current
                if time.monotonic()-received > .5 or msg.header.stamp == previous.get(cam):
                    continue
                ok, data = cv2.imencode('.jpg', bridge.imgmsg_to_cv2(msg, 'bgr8'))
                child.stdin.write(json.dumps({'image': base64.b64encode(data).decode()})+'\n')
                child.stdin.flush()
                response = None
                deadline = time.monotonic()+15
                while not rospy.is_shutdown() and time.monotonic() < deadline:
                    try:
                        response = replies.get(timeout=.2)
                        break
                    except queue.Empty:
                        if child.poll() is not None:
                            break
                if rospy.is_shutdown():
                    return
                if response is None:
                    raise RuntimeError('YOLO 推理超时或进程退出')
                frame = cv2.imdecode(__import__('numpy').frombuffer(base64.b64decode(response['image']), dtype='uint8'), cv2.IMREAD_COLOR)
                annotated = bridge.cv2_to_imgmsg(frame, 'bgr8')
                annotated.header = msg.header
                pubs[cam].publish(annotated)
                detections.publish(json.dumps(dict(camera=cam, stamp=msg.header.stamp.to_sec(), objects=response['objects'])))
                previous[cam] = msg.header.stamp
                processed = True
            if not processed:
                time.sleep(.02)
    finally:
        cleanup()


if __name__ == '__main__':
    main()
