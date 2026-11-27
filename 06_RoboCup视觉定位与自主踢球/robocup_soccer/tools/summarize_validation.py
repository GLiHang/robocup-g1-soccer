#!/usr/bin/python3
"""Summarize recorded simulations; ground truth is evaluation input only."""
import json,math
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
CASES=['truth_default_final','truth_right_toe','vision_no_ekf','vision_left_final','relative_final']

def main():
 reports=[]
 for name in CASES:
  trial=json.loads((ROOT/'validation'/(name+'.json')).read_text())
  goals=[v for v in trial['events'] if v['type']=='GOAL']
  item=dict(name=name,final=trial['final']['state'],attempts=trial['final']['attempts'],contacts=sum(v['type']=='FOOT_CONTACT' for v in trial['events']),goal=goals[-1] if goals else None)
  for source in ['vision','ekf']:
   samples=[v for v in trial['estimates'] if v.get(source)]
   if samples:
    xy=np.array([np.linalg.norm(np.asarray(v[source][:2])-v['truth'][:2]) for v in samples])
    yaw=np.array([abs(math.atan2(math.sin(v[source][2]-v['truth'][2]),math.cos(v[source][2]-v['truth'][2]))) for v in samples])
    item[source]=dict(samples=len(samples),xy_median_m=float(np.median(xy)),xy_95_m=float(np.percentile(xy,95)),yaw_median_rad=float(np.median(yaw)))
  reports.append(item)
 result=dict(cases=reports,runtime_checks=json.loads((ROOT/'validation/runtime_checks.json').read_text()),scope='Single observed run per case, not a statistical success-rate claim. Vision and relative controllers do not use Gazebo pose for navigation.',goal_test='Ball center crosses x=4.61, with radius 0.11, within the clear goal opening.')
 (ROOT/'validation/results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 fig,axes=plt.subplots(1,len(CASES),figsize=(17,4),sharex=True,sharey=True)
 for ax,name in zip(axes,CASES):
  trial=json.loads((ROOT/'validation'/(name+'.json')).read_text());samples=trial['trajectory']
  ax.plot([-4.5,4.5,4.5,-4.5,-4.5],[-3,-3,3,3,-3],color='.5',lw=1)
  ax.plot([4.5,4.5],[-1.3,1.3],color='black',lw=3);ax.plot([0,0],[-3,3],color='.8',lw=.6)
  robot=np.array([v[1][:2] for v in samples]);ball=np.array([v[2][:2] for v in samples])
  ax.plot(robot[:,0],robot[:,1],label='robot',color='#007fa3');ax.plot(ball[:,0],ball[:,1],label='ball',color='#ee7733')
  ax.scatter(*robot[0],s=14,color='#007fa3');ax.scatter(*ball[0],s=14,color='#ee7733')
  ax.set_title(name.replace('_',' '),fontsize=9);ax.set_aspect('equal');ax.set_xlim(-4.8,5);ax.set_ylim(-3.3,3.3);ax.set_xlabel('x (m)');ax.grid(alpha=.15)
 axes[0].set_ylabel('y (m)');axes[0].legend(fontsize=8,loc='lower left');fig.tight_layout();fig.savefig(str(ROOT/'validation/trajectories.png'),dpi=170);plt.close(fig)
 print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
