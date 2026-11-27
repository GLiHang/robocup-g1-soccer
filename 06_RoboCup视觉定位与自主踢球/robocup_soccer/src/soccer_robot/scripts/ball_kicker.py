#!/usr/bin/python3
"""Ball-behind approach, alignment, bounded gait strike and goal verification."""
import json
import math
import threading
import time
import numpy as np
import rospy
import tf
from geometry_msgs.msg import Twist, PointStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker
from soccer_robot.geometry import wrap, rotation, behind_ball, body_velocity


class Kicker:
    def __init__(self):
        self.mode = rospy.get_param('~mode', 'truth')
        if self.mode not in ['truth','vision','relative']:
            raise ValueError('mode must be truth, vision or relative')
        self.goal = np.array([rospy.get_param('~target_goal_x', 4.5), rospy.get_param('~target_goal_y', 0.)])
        self.stand_off = rospy.get_param('~stand_off', .46)
        self.foot_offset = rospy.get_param('~foot_offset', .10)
        self.kick_duration = rospy.get_param('~kick_duration', 1.35)
        self.kick_speed = rospy.get_param('~kick_speed', .65)
        self.maximum_attempts = rospy.get_param('~maximum_attempts', 3)
        self.lock = threading.RLock()
        self.odom, self.ball, self.observation, self.ekf_ready = None, None, None, (False, 0.)
        self.imu = None
        self.active, self.state, self.attempts = False, 'IDLE', 0
        self.stable_since, self.phase_start, self.started = None, 0., 0.
        self.last_ros, self.last_clock_wall = rospy.Time.now().to_sec(), time.monotonic()
        self.goal_scored, self.foot_contact = False, False
        self.command = np.zeros(3); self.last_tick = time.monotonic()
        self.bias = np.zeros(3)
        self.shot_yaw = 0.
        self.command_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.status_pub = rospy.Publisher('/soccer/task/status', String, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher('/soccer/task/target', Marker, queue_size=1)
        topic = '/soccer/truth/robot' if self.mode == 'truth' else rospy.get_param('~pose_topic','/soccer/ekf/odom')
        if self.mode == 'relative': topic = '/soccer/leg_odom'
        self.uses_ekf = topic == '/soccer/ekf/odom'
        self.subs = [rospy.Subscriber(topic, Odometry, self.on_odom, queue_size=1),
                     rospy.Subscriber('/pelvis_imu', Imu, self.on_imu, queue_size=1),
                     rospy.Subscriber('/soccer/goal_scored', Bool, self.on_goal, queue_size=1),
                     rospy.Subscriber('/soccer/foot_contact', Bool, self.on_contact, queue_size=1)]
        if self.mode == 'truth':
            self.subs.append(rospy.Subscriber('/soccer/truth/ball', PointStamped, self.on_ball, queue_size=1))
        else:
            self.subs += [rospy.Subscriber('/soccer/vision/observations', String, self.on_observation, queue_size=1),
                          rospy.Subscriber('/soccer/ekf/ready', Bool, self.on_ready, queue_size=1)]
        self.services = [rospy.Service('/soccer/start', Trigger, self.start), rospy.Service('/soccer/cancel', Trigger, self.cancel)]
        rospy.on_shutdown(self.shutdown)
        threading.Thread(target=self.loop, daemon=True).start()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        rpy = tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])
        with self.lock:
            self.odom = (msg, time.monotonic(), np.array([msg.pose.pose.position.x,msg.pose.pose.position.y,rpy[2]]), rpy)

    def on_ball(self,msg):
        with self.lock:self.ball = (np.array([msg.point.x,msg.point.y]),time.monotonic(),msg.header.stamp.to_sec())

    def on_imu(self,msg):
        q=msg.orientation
        with self.lock:self.imu=(tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w]),time.monotonic())

    def on_observation(self,msg):
        value = json.loads(msg.data)
        with self.lock:self.observation = (value,time.monotonic())

    def on_ready(self,msg):
        with self.lock:self.ekf_ready = (msg.data,time.monotonic())

    def on_goal(self,msg):
        with self.lock:self.goal_scored = msg.data

    def on_contact(self,msg):
        with self.lock:self.foot_contact = msg.data

    def clock_running(self):
        now = rospy.Time.now().to_sec()
        if now != self.last_ros:
            self.last_ros,self.last_clock_wall = now,time.monotonic()
        return now > 0 and time.monotonic()-self.last_clock_wall < .3

    def fresh(self, now, need_ball=True):
        if not self.clock_running() or self.odom is None or now-self.odom[1] > .4:
            return False
        if self.imu is None or now-self.imu[1]>.35 or max(abs(self.imu[0][0]),abs(self.imu[0][1]))>.6:
            return False
        msg,wall,pose,rpy = self.odom
        if rospy.Time.now().to_sec()-msg.header.stamp.to_sec() > .6:
            return False
        if abs(rpy[0]) > .6 or abs(rpy[1]) > .6:
            return False
        if self.mode == 'truth':
            return not need_ball or self.ball is not None and now-self.ball[1]<.5
        if self.uses_ekf and (not self.ekf_ready[0] or now-self.ekf_ready[1]>.4):
            return False
        if not need_ball:return True
        if self.observation is None or now-self.observation[1] > .65:return False
        value = self.observation[0]
        if rospy.Time.now().to_sec()-value['stamp'] > .85:return False
        return value.get('ball') is not None and value.get('goal') is not None

    def start(self, req):
        with self.lock:
            if self.active:return TriggerResponse(False,'任务正在运行')
            if not self.fresh(time.monotonic()):return TriggerResponse(False,'等待新鲜定位、足球与球门观测；检查仿真是否播放')
            if self.mode=='truth' and (abs(self.ball[0][0])>4.4 or abs(self.ball[0][1])>2.9):
                return TriggerResponse(False,'足球已出界，请重新启动场景设置初始位置')
            try:
                rospy.ServiceProxy('/soccer/referee/reset',Trigger)()
            except rospy.ServiceException as exc:return TriggerResponse(False,str(exc))
            self.active=True;self.state='APPROACH';self.started=rospy.Time.now().to_sec()
            self.attempts=0;self.goal_scored=False;self.foot_contact=False;self.stable_since=None
            self.command[:]=0
            self.bias[:]=0
            return TriggerResponse(True,'开始接近、对准与触球')

    def cancel(self,req):
        with self.lock:
            self.active=False;self.state='CANCELLED';self.stop()
            return TriggerResponse(True,'任务已停止')

    def stop(self):
        self.command[:]=0;self.command_pub.publish(Twist())

    def shutdown(self):
        self.active=False
        for _ in range(3):self.stop()

    def publish_status(self, extra=None):
        value=dict(state=self.state,active=self.active,mode=self.mode,attempts=self.attempts,foot_contact=self.foot_contact)
        if extra:value.update(extra)
        self.status_pub.publish(json.dumps(value,ensure_ascii=False))

    def loop(self):
        while not rospy.is_shutdown():
            now = time.monotonic()
            try:
                with self.lock:self.tick(now)
            except Exception as exc:
                rospy.logerr_throttle(2,'soccer controller: %s',exc)
                with self.lock:self.active=False;self.state='ERROR';self.stop();self.publish_status(dict(error=str(exc)))
            time.sleep(.05)

    def tick(self, now):
        dt=min(.1,max(.01,now-self.last_tick));self.last_tick=now
        if not self.active:
            self.clock_running()
            self.publish_status();return
        if self.goal_scored:
            self.active=False;self.state='GOAL';self.stop();self.publish_status();return
        if not self.fresh(now,need_ball=self.state not in ['KICK','VERIFY']):
            self.active=False;self.state='DATA_LOST';self.stop();self.publish_status();return
        stamp = rospy.Time.now().to_sec()
        if stamp-self.started > rospy.get_param('~mission_timeout',150.):
            self.active=False;self.state='TIMEOUT';self.stop();self.publish_status();return
        pose=self.odom[2]
        target_cmd=np.zeros(3);extra={}
        if self.state=='KICK':
            elapsed=stamp-self.phase_start
            target_cmd[:]=[self.kick_speed,0.,np.clip(2.5*wrap(self.shot_yaw-self.imu[0][2])+self.bias[2],-.5,.5)]
            if elapsed>=self.kick_duration:
                self.state='VERIFY';self.phase_start=stamp;target_cmd[:]=0
        elif self.state=='VERIFY':
            if stamp-self.phase_start>14.:
                if self.attempts>=self.maximum_attempts:
                    self.active=False;self.state='NO_GOAL'
                elif self.fresh(now):
                    self.state='APPROACH';self.stable_since=None
                else:
                    self.active=False;self.state='BALL_OUT_OF_VIEW'
        else:
            if self.mode=='truth':
                ball,goal=self.ball[0],self.goal
                ball_body=rotation(pose[2]).T@(ball-pose[:2])
                goal_body=rotation(pose[2]).T@(goal-pose[:2])
            else:
                ball_body=np.array(self.observation[0]['ball'][:2])
                goal_body=np.array(self.observation[0]['goal'][:2])
                ball=pose[:2]+rotation(pose[2])@ball_body
                goal=pose[:2]+rotation(pose[2])@goal_body
            # The relative strategy performs all navigation directly in the camera-derived body frame.
            # Global strategies use localization to retain a fixed map goal while the ball is observed.
            if self.mode=='vision':goal=self.goal
            if self.mode!='relative' and (abs(ball[0])>4.6 or abs(ball[1])>3.2 or abs(pose[0])>5.2 or abs(pose[1])>3.7):
                self.active=False;self.state='OUT_OF_FIELD';self.stop();self.publish_status();return
            if self.mode=='relative':
                stand,direction,detour=behind_ball([0,0],ball_body,goal_body,self.stand_off)
                if not detour:stand+=self.foot_offset*np.array([-direction[1],direction[0]])
                error=stand;heading=math.atan2(direction[1],direction[0])
            else:
                stand,direction,detour=behind_ball(pose[:2],ball,goal,self.stand_off)
                if not detour:stand+=self.foot_offset*np.array([-direction[1],direction[0]])
                error=rotation(pose[2]).T@(stand-pose[:2])
                heading=wrap(math.atan2(direction[1],direction[0])-pose[2])
            target_cmd[:]=body_velocity(error,heading,rospy.get_param('~approach_speed',.27))
            # The reused gait has small neutral yaw/lateral drift. Integral correction
            # removes steady alignment error instead of waiting forever at a threshold.
            if np.linalg.norm(error)<.45:self.bias[:2]+=np.clip(error,-.2,.2)*.4*dt
            else:self.bias[:2]*=.98
            if abs(heading)<.5:self.bias[2]+=.7*heading*dt
            else:self.bias[2]*=.98
            self.bias=np.clip(self.bias,[-.10,-.10,-.32],[.10,.10,.32])
            if abs(heading)<.65:target_cmd[:2]+=self.bias[:2]
            target_cmd[2]=np.clip(target_cmd[2]+self.bias[2],-.9,.9)
            extra=dict(ball_body=ball_body.tolist(),position_error=error.tolist(),heading_error=float(heading),detour=detour)
            aligned=np.linalg.norm(error)<.045 and abs(heading)<.07 and abs(ball_body[1]+self.foot_offset)<.028 and not detour
            if aligned:
                self.state='ALIGN'
                if self.stable_since is None:self.stable_since=stamp
                if stamp-self.stable_since>.35:
                    self.state='KICK';self.phase_start=stamp;self.attempts+=1
                    self.shot_yaw=wrap(self.imu[0][2]+heading)
            else:self.state='APPROACH';self.stable_since=None
            marker=Marker();marker.header.frame_id='map';marker.header.stamp=rospy.Time.now();marker.ns='stand';marker.id=0
            marker.type=Marker.SPHERE;marker.action=Marker.ADD;marker.pose.orientation.w=1
            position=pose[:2]+rotation(pose[2])@error
            marker.pose.position.x,marker.pose.position.y=position;marker.pose.position.z=.15
            marker.scale.x=marker.scale.y=marker.scale.z=.15;marker.color.g=1.;marker.color.a=.9
            self.marker_pub.publish(marker)
        # Bound command changes during gait transitions; shutdown/data loss bypasses this ramp.
        limits=np.array([.7,.45,2.])*dt
        self.command += np.clip(target_cmd-self.command,-limits,limits)
        if not self.active:self.command[:]=0
        message=Twist();message.linear.x,message.linear.y,message.angular.z=self.command
        self.command_pub.publish(message);self.publish_status(extra)


if __name__=='__main__':
    rospy.init_node('soccer_ball_kicker');Kicker();rospy.spin()
