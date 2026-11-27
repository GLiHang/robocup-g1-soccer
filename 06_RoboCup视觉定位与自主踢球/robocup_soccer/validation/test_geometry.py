#!/usr/bin/python3
import unittest
import numpy as np
from soccer_robot.geometry import match_field,rotation,MAP_POINTS,behind_ball,wrap


class GeometryTests(unittest.TestCase):
 def test_localization_from_noisy_field(self):
  truth=np.array([-2.5,.4,.25]);q=(MAP_POINTS-truth[:2])@rotation(truth[2]);q=q[(q[:,0]>.3)&(np.linalg.norm(q,axis=1)<6)]
  q=q+np.random.RandomState(4).normal(0,.008,q.shape)
  result=match_field(q,truth+np.array([.15,-.12,.06]))
  self.assertIsNotNone(result)
  self.assertLess(np.linalg.norm(result['pose']-truth),.025)
 def test_goal_only_and_wrong_orientation(self):
  truth=np.array([-1.,.3,-.1]);world=np.array([[4.5,1.3],[4.5,-1.3]])
  posts=(world-truth[:2])@rotation(truth[2]);result=match_field([],truth+np.array([.2,.1,.05]),posts)
  self.assertIsNotNone(result)
  np.testing.assert_allclose(result['pose'],truth,atol=1e-6)
 def test_unobservable_single_line_rejected(self):
  q=np.column_stack([np.linspace(1,4,120),np.zeros(120)])
  self.assertIsNone(match_field(q,[0,3.,0]))
 def test_approach_avoids_front_of_ball(self):
  stand,direction,detour=behind_ball([.25,0],[0,0],[4.5,0])
  self.assertTrue(detour);self.assertGreater(abs(stand[1]),.5);self.assertLess(stand[0],0)
  target,direction,detour=behind_ball([-2,0],[0,0],[4.5,0])
  self.assertFalse(detour);self.assertLess(target[0],-.4)
 def test_yaw_wrap(self):
  self.assertAlmostEqual(wrap(2*np.pi+.2),.2)


if __name__=='__main__':unittest.main()
