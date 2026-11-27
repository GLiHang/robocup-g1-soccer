#!/usr/bin/python3
"""Scoring / validation only. This node never publishes a navigation target or force."""
import json
import rospy
from gazebo_msgs.msg import ModelStates, ContactsState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse


def main():
    rospy.init_node('soccer_referee')
    scored, contacts, previous, epoch = [False], [], [None], [rospy.Time.now().to_sec()]
    goal = rospy.Publisher('/soccer/goal_scored', Bool, queue_size=1, latch=True)
    contact = rospy.Publisher('/soccer/foot_contact', Bool, queue_size=1, latch=True)
    events = rospy.Publisher('/soccer/referee/events', String, queue_size=10)
    goal.publish(False); contact.publish(False)

    def reset(req):
        scored[0] = False; contacts.clear(); previous[0] = None; epoch[0] = rospy.Time.now().to_sec()
        goal.publish(False); contact.publish(False)
        return TriggerResponse(True, '进球与触球记录已清零')

    def collision(msg):
        for state in msg.states:
            names = state.collision1_name+' '+state.collision2_name
            if 'soccer_ball' in names and ('left_ankle_roll_link' in names or 'right_ankle_roll_link' in names):
                if not contacts or rospy.Time.now().to_sec()-contacts[-1]['stamp'] > .15:
                    event = dict(type='FOOT_CONTACT', stamp=rospy.Time.now().to_sec(), collisions=names,
                                 force=[state.total_wrench.force.x, state.total_wrench.force.y, state.total_wrench.force.z],
                                 positions=[[p.x,p.y,p.z] for p in state.contact_positions],
                                 normals=[[n.x,n.y,n.z] for n in state.contact_normals])
                    contacts.append(event); events.publish(json.dumps(event)); contact.publish(True)

    def states(msg):
        try:
            index = msg.name.index('soccer_ball')
        except ValueError:
            return
        p, v = msg.pose[index].position, msg.twist[index].linear
        now = rospy.Time.now().to_sec()
        if previous[0] is not None and not scored[0]:
            old = previous[0]
            # Ball center must clear the line by its 0.11 m radius.
            if old[0] < 4.61 <= p.x and p.x > old[0]:
                t = (4.61-old[0])/(p.x-old[0])
                y, z = old[1]+t*(p.y-old[1]), old[2]+t*(p.z-old[2])
                if abs(y) <= 1.145 and .105 <= z <= 1.645:
                    scored[0] = True; goal.publish(True)
                    event = dict(type='GOAL', stamp=now, crossing=[4.61, y, z],
                                 velocity=[v.x, v.y, v.z], foot_contacts=len(contacts), elapsed=now-epoch[0])
                    events.publish(json.dumps(event)); rospy.loginfo('进球：%s', event)
        previous[0] = [p.x, p.y, p.z]

    subscribers = [rospy.Subscriber('/soccer/ball_contacts', ContactsState, collision, queue_size=20),
                   rospy.Subscriber('/gazebo/model_states', ModelStates, states, queue_size=1)]
    service = rospy.Service('/soccer/referee/reset', Trigger, reset)
    rospy.spin()


if __name__ == '__main__':
    main()
