#!/usr/bin/python3
import argparse,json,math,time,threading
from pathlib import Path
import numpy as np
import rospy,rospkg,tf,cv2
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
p=argparse.ArgumentParser();p.add_argument('--name',default='trial');p.add_argument('--timeout',type=float,default=150.);a=p.parse_args(rospy.myargv()[1:])
rospy.init_node('soccer_trial_validation',anonymous=True)
root=Path(rospkg.RosPack().get_path('soccer_robot')).parent.parent/'validation';root.mkdir(exist_ok=True)
lock=threading.RLock();latest={};states=[];events=[];trajectory=[];estimates=[];commands=[]
def model(msg):
 try:
  r=msg.pose[msg.name.index('g1_12dof_gazebo')];b=msg.pose[msg.name.index('soccer_ball')];vel=msg.twist[msg.name.index('soccer_ball')]
 except ValueError:return
 q=r.orientation;pose=[r.position.x,r.position.y,tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]]
 with lock:latest['truth']=[rospy.Time.now().to_sec(),pose,[b.position.x,b.position.y,b.position.z],r.position.z,math.hypot(vel.linear.x,vel.linear.y)]
def status(msg):
 value=json.loads(msg.data)
 with lock:
  latest['state']=value
  if not states or states[-1]['state']!=value['state']:
   states.append(dict(stamp=rospy.Time.now().to_sec(),**value));print('STATE',value,flush=True)
def event(msg):
 value=json.loads(msg.data);events.append(value);print('EVENT',value,flush=True)
def estimate(msg,name):
 v=msg.pose.pose;q=v.orientation
 with lock:latest[name]=[v.position.x,v.position.y,tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]]
def cmd(msg):
 commands.append([rospy.Time.now().to_sec(),msg.linear.x,msg.linear.y,msg.angular.z])
subs=[rospy.Subscriber('/gazebo/model_states',ModelStates,model,queue_size=1),rospy.Subscriber('/soccer/task/status',String,status,queue_size=1),rospy.Subscriber('/soccer/referee/events',String,event,queue_size=20),rospy.Subscriber('/soccer/vision/odom',Odometry,estimate,callback_args='vision',queue_size=1),rospy.Subscriber('/soccer/ekf/odom',Odometry,estimate,callback_args='ekf',queue_size=1),rospy.Subscriber('/cmd_vel',Twist,cmd,queue_size=1)]
rospy.wait_for_service('/soccer/start',timeout=30)
start=rospy.ServiceProxy('/soccer/start',Trigger);cancel=rospy.ServiceProxy('/soccer/cancel',Trigger)
started=time.monotonic();response=None
while time.monotonic()-started<25:
 response=start()
 if response.success:break
 print(response.message,flush=True);time.sleep(.5)
if not response.success:raise RuntimeError(response.message)
begin=rospy.Time.now().to_sec();wall=time.monotonic();previous_log=0
while not rospy.is_shutdown() and time.monotonic()-wall<a.timeout:
 time.sleep(.2)
 with lock:
  sample=latest.get('truth');current=latest.get('state',{})
  if sample:
   trajectory.append(sample)
   if 'vision' in latest:estimates.append(dict(stamp=sample[0],truth=sample[1],vision=latest['vision'],ekf=latest.get('ekf')))
   if time.monotonic()-previous_log>3:
    print('POSITION',sample,flush=True);previous_log=time.monotonic()
  if current.get('state') in ['GOAL','DATA_LOST','NO_GOAL','TIMEOUT','ERROR','BALL_OUT_OF_VIEW','OUT_OF_FIELD','CANCELLED']:break
final=latest.get('state',{})
if final.get('state')=='GOAL':time.sleep(1.3)
cancel()
report=dict(name=a.name,final=final,elapsed_ros=rospy.Time.now().to_sec()-begin,elapsed_wall=time.monotonic()-wall,states=states,events=events,trajectory=trajectory,estimates=estimates,commands=commands)
(root/(a.name+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2))
try:
 im=rospy.wait_for_message('/soccer/overview/image_raw',Image,timeout=3)
 cv2.imwrite(str(root/(a.name+'.jpg')),CvBridge().imgmsg_to_cv2(im,'bgr8'))
except Exception as exc:print(exc)
print('FINAL',final,'contacts',len([v for v in events if v['type']=='FOOT_CONTACT']),flush=True)
