#!/usr/bin/python3
"""Recorded RGB-D regression: a gray goal with a YOLO box covering one upright."""
import importlib.util
import json
import threading
import time
import unittest
from collections import deque
from pathlib import Path
import numpy as np
import rospy
import tf
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo

ROOT=Path(__file__).resolve().parent.parent
spec=importlib.util.spec_from_file_location('visual_localizer',str(ROOT/'src/soccer_robot/scripts/visual_localizer.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

class Publisher:
 def __init__(self):self.messages=[]
 def publish(self,value):self.messages.append(value)

class FixtureTest(unittest.TestCase):
 def test_partial_gray_goal_recovers_full_center(self):
  f=np.load(str(ROOT/'validation/partial_gray_goal.npz'));node=module.Localizer.__new__(module.Localizer)
  stamp=rospy.Time.from_sec(1.);bridge=CvBridge();node.bridge=bridge;rgb=bridge.cv2_to_imgmsg(f['image'],'bgr8');depth=bridge.cv2_to_imgmsg(f['depth'].astype(np.float32),'32FC1')
  rgb.header.stamp=depth.header.stamp=stamp
  node.frames={'horizontal':deque([(rgb,depth,time.monotonic())])};node.imu=deque([(1.,f['rpy'])]);node.infos={'horizontal':CameraInfo(K=f['K'].reshape(-1).tolist())}
  node.lock=threading.RLock();node.seed=np.array([-2.5,0,0.]);node.features={};node.ball=node.goal=node.posts=None
  level=tf.transformations.euler_matrix(f['rpy'][0],f['rpy'][1],0)[:3,:3]
  extrinsic=np.eye(4);extrinsic[:3,:3]=level.T@f['R'];extrinsic[:3,3]=level.T@f['origin']
  class Listener:
   def lookupTransform(self,*args):return extrinsic[:3,3],tf.transformations.quaternion_from_matrix(extrinsic)
  node.listener=Listener()
  for name in ['observation_pub','status_pub','pose_pub','odom_pub']:setattr(node,name,Publisher())
  original=module.rospy.get_param;module.rospy.get_param=lambda *args:.75
  try:node.measure(dict(camera='horizontal',stamp=1.,objects=[dict(class_name='goal',confidence=.9,xyxy=f['box'].tolist())]))
  finally:module.rospy.get_param=original
  observation=json.loads(node.observation_pub.messages[-1]);self.assertIsNotNone(observation['goal']);self.assertTrue(observation['matching'])
  self.assertLess(np.linalg.norm(np.asarray(observation['goal'])-[7.,.09]),.12)
  pose=node.pose_pub.messages[-1].pose.pose
  self.assertLess(np.linalg.norm([pose.position.x+2.5,pose.position.y]),.12)

if __name__=='__main__':unittest.main()
