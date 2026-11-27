#!/usr/bin/python3
"""Integration checks for cancellation and a paused simulation's wall-clock stop."""
import json,time
from pathlib import Path
import rospy,rospkg
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger,Empty
rospy.init_node('soccer_runtime_checks',anonymous=True)
latest={}
def state(m):latest['status']=json.loads(m.data)
def command(m):latest['command']=[m.linear.x,m.linear.y,m.angular.z]
subs=[rospy.Subscriber('/soccer/task/status',String,state,queue_size=1),rospy.Subscriber('/cmd_vel',Twist,command,queue_size=1)]
rospy.wait_for_service('/soccer/start',timeout=20);start=rospy.ServiceProxy('/soccer/start',Trigger);cancel=rospy.ServiceProxy('/soccer/cancel',Trigger)
def begin():
 for _ in range(30):
  result=start()
  if result.success:return
  time.sleep(.1)
 raise RuntimeError(result.message)
def wait(predicate,timeout=2.):
 wall=time.monotonic()
 while time.monotonic()-wall<timeout:
  if predicate():return
  time.sleep(.02)
 raise AssertionError(latest)
begin();time.sleep(.4);assert cancel().success
wait(lambda:latest.get('status',{}).get('state')=='CANCELLED' and latest.get('command')==[0.,0.,0.])
report={'cancel_stops':True}
begin();time.sleep(.3)
rospy.ServiceProxy('/gazebo/pause_physics',Empty)();wall=time.monotonic()
try:
 wait(lambda:latest.get('status',{}).get('state')=='DATA_LOST' and latest.get('command')==[0.,0.,0.])
 report.update(pause_stops=True,pause_wall_seconds=time.monotonic()-wall,paused_start_rejected=not start().success)
 assert report['paused_start_rejected']
finally:rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
time.sleep(.6);cancel()
root=Path(rospkg.RosPack().get_path('soccer_robot')).parent.parent
(root/'validation/runtime_checks.json').write_text(json.dumps(report,indent=2));print(report)
