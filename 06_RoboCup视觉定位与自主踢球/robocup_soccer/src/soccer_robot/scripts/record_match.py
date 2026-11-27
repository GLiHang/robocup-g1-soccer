#!/usr/bin/python3
import argparse
import json
import threading
import time
from pathlib import Path
import cv2
import rospy
import rospkg
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser(description='记录球场俯视图与任务状态')
    parser.add_argument('--output',default='media/match.mp4');parser.add_argument('--seconds',type=float,default=120.)
    a=parser.parse_args(rospy.myargv()[1:]);rospy.init_node('soccer_match_recorder',anonymous=True)
    root=Path(rospkg.RosPack().get_path('soccer_robot')).parent.parent;target=root/a.output
    if target.exists():raise SystemExit('输出已存在，请更换 --output')
    target.parent.mkdir(parents=True,exist_ok=True)
    latest,status,events,lock=[None],['IDLE'],[],threading.Lock()
    completed=[None]
    def image(msg):
        with lock:latest[0]=msg
    def state(msg):
        value=json.loads(msg.data)
        with lock:
            if not events or value['state']!=events[-1]['state']:
                events.append(dict(stamp=rospy.Time.now().to_sec(),**value))
            status[0]=value['state']
            if value['state']=='GOAL' and completed[0] is None:completed[0]=rospy.Time.now().to_sec()
    subs=[rospy.Subscriber('/soccer/overview/image_raw',Image,image,queue_size=1),rospy.Subscriber('/soccer/task/status',String,state,queue_size=1)]
    bridge,writer,previous,start= CvBridge(),None,None,time.monotonic()
    first_stamp,frames_written,previous_frame,goal_end=None,0,None,None
    try:
        while not rospy.is_shutdown() and time.monotonic()-start<a.seconds:
            time.sleep(.01)
            with lock:msg,current=latest[0],status[0]
            if msg is None:
                if time.monotonic()-start>20:raise RuntimeError('没有收到俯视图像')
                continue
            if previous==msg.header.stamp:continue
            frame=bridge.imgmsg_to_cv2(msg,'bgr8').copy()
            if first_stamp is None:first_stamp=msg.header.stamp.to_sec()
            elapsed=max(0.,msg.header.stamp.to_sec()-first_stamp)
            cv2.putText(frame,'G1 RoboCup | '+current+' | %.1fs'%elapsed,(18,32),0,.8,(10,10,10),2)
            if writer is None:
                writer=cv2.VideoWriter(str(target),cv2.VideoWriter_fourcc(*'mp4v'),15,(frame.shape[1],frame.shape[0]))
                if not writer.isOpened():raise RuntimeError('无法写入视频')
            target_index=int(elapsed*15)
            while frames_written<target_index:
                writer.write(frame if previous_frame is None else previous_frame);frames_written+=1
            if frames_written==target_index:
                writer.write(frame);frames_written+=1
            previous=msg.header.stamp;previous_frame=frame
            if completed[0] is not None and goal_end is None:goal_end=completed[0]+1.
            if goal_end is not None and msg.header.stamp.to_sec()>=goal_end:break
    finally:
        if writer:writer.release()
        target.with_suffix('.json').write_text(json.dumps(events,ensure_ascii=False,indent=2))
    print('录像：',target)


if __name__=='__main__':main()
