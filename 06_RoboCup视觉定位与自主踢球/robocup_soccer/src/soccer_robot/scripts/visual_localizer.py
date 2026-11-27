#!/usr/bin/python3
"""YOLO RGB detections + depth, post matching and field-line ICP. No Gazebo state APIs."""
import json
import math
import threading
import time
from collections import deque
import cv2
import numpy as np
import rospy
import tf
import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from scipy.spatial import cKDTree
from soccer_robot.geometry import match_field, wrap, rotation


class Localizer:
    def __init__(self):
        self.bridge,self.listener=CvBridge(),tf.TransformListener()
        self.frames={cam:deque(maxlen=20) for cam in ['horizontal','normal']}
        self.imu=deque(maxlen=1600);self.infos={};self.features={};self.ball=None;self.goal=None;self.posts=None
        self.seed=np.array([rospy.get_param('/soccer/initial_x',-2.5),rospy.get_param('/soccer/initial_y',0.),rospy.get_param('/soccer/initial_yaw',0.)],float)
        self.previous_leg=None;self.lock=threading.RLock();self.queue=deque(maxlen=2)
        self.pose_pub=rospy.Publisher('/soccer/vision/pose',PoseWithCovarianceStamped,queue_size=1)
        self.odom_pub=rospy.Publisher('/soccer/vision/odom',Odometry,queue_size=1)
        self.observation_pub=rospy.Publisher('/soccer/vision/observations',String,queue_size=1)
        self.status_pub=rospy.Publisher('/soccer/vision/status',String,queue_size=1)
        self.subs=[];self.synchronizers=[]
        for cam in self.frames:
            prefix='/d435_'+cam
            rgb=message_filters.Subscriber(prefix+'/color/image_raw',Image,queue_size=1)
            depth=message_filters.Subscriber(prefix+'/depth/image_raw',Image,queue_size=1)
            sync=message_filters.ApproximateTimeSynchronizer([rgb,depth],8,.04)
            sync.registerCallback(self.frame,cam)
            self.synchronizers.append(sync);self.subs.extend([rgb,depth])
            self.subs.append(rospy.Subscriber(prefix+'/depth/camera_info',CameraInfo,self.info,callback_args=cam,queue_size=1))
        self.subs.extend([rospy.Subscriber('/pelvis_imu',Imu,self.imu_message,queue_size=20),
                          rospy.Subscriber('/soccer_vision/detections',String,self.detections,queue_size=1),
                          rospy.Subscriber('/soccer/leg_odom',Odometry,self.leg_message,queue_size=1),
                          rospy.Subscriber('/soccer/ekf/odom',Odometry,self.ekf_message,queue_size=1),
                          rospy.Subscriber('/initialpose',PoseWithCovarianceStamped,self.initial_pose,queue_size=1)])
        threading.Thread(target=self.process,daemon=True).start()

    def frame(self,rgb,depth,cam):
        with self.lock:self.frames[cam].append((rgb,depth,time.monotonic()))

    def info(self,msg,cam):self.infos[cam]=msg

    def imu_message(self,msg):
        q=msg.orientation
        with self.lock:self.imu.append((msg.header.stamp.to_sec(),tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])))

    def leg_message(self,msg):
        q=msg.pose.pose.orientation
        value=np.array([msg.pose.pose.position.x,msg.pose.pose.position.y,tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]])
        with self.lock:
            if self.previous_leg is not None:
                old=self.previous_leg
                self.seed[:2]+=rotation(self.seed[2]-old[2])@(value[:2]-old[:2])
                self.seed[2]=wrap(self.seed[2]+wrap(value[2]-old[2]))
            self.previous_leg=value

    def ekf_message(self,msg):
        q=msg.pose.pose.orientation
        with self.lock:self.seed[:]=[msg.pose.pose.position.x,msg.pose.pose.position.y,tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]]

    def initial_pose(self,msg):
        q=msg.pose.pose.orientation
        with self.lock:self.seed[:]=[msg.pose.pose.position.x,msg.pose.pose.position.y,tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]]

    def detections(self,msg):
        value=json.loads(msg.data)
        with self.lock:self.queue.append(value)

    def process(self):
        while not rospy.is_shutdown():
            with self.lock:value=self.queue.popleft() if self.queue else None
            if value is None:time.sleep(.01);continue
            try:self.measure(value)
            except (tf.LookupException,tf.ExtrapolationException,tf.ConnectivityException):pass
            except Exception as exc:rospy.logwarn_throttle(2,'visual localization: %s',exc)

    def measure(self,detections):
        cam,stamp=detections['camera'],detections['stamp']
        with self.lock:
            if not self.frames[cam] or not self.imu or cam not in self.infos:return
            rgb_msg,depth_msg,received=min(self.frames[cam],key=lambda value:abs(value[0].header.stamp.to_sec()-stamp))
            if abs(rgb_msg.header.stamp.to_sec()-stamp)>.045 or time.monotonic()-received>.8:return
            imu_stamp,rpy=min(self.imu,key=lambda value:abs(value[0]-stamp))
            if abs(imu_stamp-stamp)>.08:return
        image=self.bridge.imgmsg_to_cv2(rgb_msg,'bgr8')
        depth=self.bridge.imgmsg_to_cv2(depth_msg,desired_encoding='passthrough').astype(float)
        if depth_msg.encoding in ['16UC1','mono16']:depth*=.001
        if depth.shape!=image.shape[:2]:return
        info=self.infos[cam];K=np.array(info.K).reshape(3,3)
        trans,quat=self.listener.lookupTransform('pelvis','d435_'+cam+'_depth_optical_frame',rospy.Time(0))
        extrinsic=tf.transformations.quaternion_matrix(quat);extrinsic[:3,3]=trans
        level=tf.transformations.euler_matrix(rpy[0],rpy[1],0)[:3,:3]
        R=level@extrinsic[:3,:3];origin=level@extrinsic[:3,3]

        def project(u,v,z):
            optical=np.column_stack([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z])
            return optical@R.T+origin

        ys,xs=np.mgrid[0:image.shape[0]:2,0:image.shape[1]:2]
        z=depth[ys,xs];hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)[ys,xs]
        valid=np.isfinite(z)&(z>.25)&(z<12.)&(hsv[:,:,1]<65)&(hsv[:,:,2]>110)
        u,v,z=xs[valid],ys[valid],z[valid]
        points=project(u,v,z)
        # Known pelvis height selects actual floor markings, excluding own arms and goal bars.
        height=points[:,2]+rospy.get_param('~robot_height',.75)
        floor=points[(abs(height-.007)<.065)&(hsv[:,:,2][valid]>175)&(np.linalg.norm(points[:,:2],axis=1)>.4),:2]
        if len(floor)>700:floor=floor[np.linspace(0,len(floor)-1,700).astype(int)]
        new_ball,new_goal,new_posts=None,None,None
        for obj in sorted(detections['objects'],key=lambda value:-value['confidence']):
            x1,y1,x2,y2=map(float,obj['xyxy'])
            if obj['class_name']=='ball' and new_ball is None and obj['confidence']>.5:
                cx,cy=(x1+x2)/2,(y1+y2)/2;bw,bh=x2-x1,y2-y1
                if min(bw,bh)<5:continue
                xa,xb=max(0,int(cx-bw*.14)),min(depth.shape[1],int(cx+bw*.14)+1)
                ya,yb=max(0,int(cy-bh*.14)),min(depth.shape[0],int(cy+bh*.14)+1)
                patch=depth[ya:yb,xa:xb];valid_depth=patch[np.isfinite(patch)&(patch>.25)&(patch<10)]
                if len(valid_depth)<5:continue
                surface=project(np.array([cx]),np.array([cy]),np.array([np.median(valid_depth)]))[0]
                ray=surface-origin;center=surface+.106*ray/max(np.linalg.norm(ray),1e-6)
                if abs(center[2]+.75-.11)<.18 and np.linalg.norm(center[:2])>.1:
                    new_ball=center
            elif obj['class_name']=='goal':
                # YOLO may box only one upright. Use the complete elevated achromatic
                # depth features and known post spacing to recover both uprights.
                inside=(height>.22)&(height<1.65)
                selected=points[inside,:2]
                selected=selected[np.linalg.norm(selected,axis=1)>1.2]
                centers=self.cluster_posts(selected)
                best=None
                for i in range(len(centers)):
                    for j in range(i):
                        error=abs(np.linalg.norm(centers[i]-centers[j])-2.6)
                        if error<.25 and (best is None or error<best[0]):best=(error,centers[i],centers[j])
                if best:
                    new_posts=np.array(best[1:])
                    new_posts+=.035*new_posts/np.maximum(np.linalg.norm(new_posts,axis=1)[:,None],1e-6)
                    new_goal=new_posts.mean(axis=0)
        with self.lock:
            self.features[cam]=(floor,stamp)
            if new_ball is not None:self.ball=(new_ball,stamp)
            if new_goal is not None:self.goal=(new_goal,stamp);self.posts=(new_posts,stamp)
            floor_sets=[points for points,t in self.features.values() if abs(t-stamp)<.3 and len(points)]
            combined=np.concatenate(floor_sets) if floor_sets else np.empty((0,2))
            posts=self.posts[0] if self.posts is not None and abs(stamp-self.posts[1])<.35 else None
            seed=self.seed.copy()
            ball=self.ball[0].tolist() if self.ball is not None and abs(stamp-self.ball[1])<.35 else None
            goal=self.goal[0].tolist() if self.goal is not None and abs(stamp-self.goal[1])<.5 else None
        result=match_field(combined,seed,posts)
        observation=dict(stamp=stamp,ball=ball,goal=goal,points=len(combined),matching=result is not None,
                         roll=float(rpy[0]),pitch=float(rpy[1]),camera=cam)
        self.observation_pub.publish(json.dumps(observation))
        if result is None:
            self.status_pub.publish('WAITING_FOR_LANDMARKS');return
        pose=result['pose']
        with self.lock:self.seed=pose.copy()
        output=PoseWithCovarianceStamped();output.header.stamp=rgb_msg.header.stamp;output.header.frame_id='map'
        output.pose.pose.position.x,output.pose.pose.position.y=pose[:2];output.pose.pose.position.z=.75
        q=tf.transformations.quaternion_from_euler(0,0,pose[2])
        output.pose.pose.orientation.x,output.pose.pose.orientation.y,output.pose.pose.orientation.z,output.pose.pose.orientation.w=q
        for index,value in zip([0,7,35],result['covariance']):output.pose.covariance[index]=float(value)
        self.pose_pub.publish(output)
        odom=Odometry();odom.header=output.header;odom.child_frame_id='pelvis';odom.pose=output.pose
        self.odom_pub.publish(odom)
        self.status_pub.publish(json.dumps(dict(state='MATCHED',rms=result['rms'],points=result['points'],goal_anchors=result['goal_anchors'])))

    @staticmethod
    def cluster_posts(points):
        if len(points)<8:return []
        points=np.asarray(points);tree=cKDTree(points);visited=set();centers=[]
        for start in range(len(points)):
            if start in visited:continue
            visited.add(start);queue=[start];cluster=[]
            while queue:
                index=queue.pop();cluster.append(index)
                for neighbor in tree.query_ball_point(points[index],.10):
                    if neighbor not in visited:visited.add(neighbor);queue.append(neighbor)
            if len(cluster)>=5:centers.append(np.median(points[cluster],axis=0))
        return centers


if __name__=='__main__':
    rospy.init_node('soccer_visual_localizer');Localizer();rospy.spin()
