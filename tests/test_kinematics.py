import json
import math
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"lib"))
from kinematics import LEGS, TRIPODS, body_to_leg, neutral, forward, inverse, rotate
from gait import Crawl


class KinematicsTest(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/"config.json").read_text())

    def test_inverse_roundtrip_workspace(self):
        count=0
        for yaw in (-.5,0,.5):
            for pitch in (-.3,0,.5):
                for knee in (.8,1.3,2.):
                    q=[yaw,pitch,knee]
                    p=forward(q,self.cfg["lengths"])
                    if math.hypot(p[0],p[1]) <= self.cfg["lengths"][0]:
                        continue
                    actual=forward(inverse(p,self.cfg),self.cfg["lengths"])
                    self.assertLess(math.dist(p,actual),.001)
                    count+=1
        self.assertGreater(count,15)

    def test_reject_invalid_targets(self):
        for p in ([1,0,0],[0,0,0],[float('nan'),0,0],[-.08,0,-.07]):
            with self.assertRaises(ValueError):inverse(p,self.cfg)

    def test_default_gait_trajectories(self):
        for command in ([1,0],[-1,0],[0,1],[0,-1],[1,1],[-1,-1]):
            g=Crawl(self.cfg)
            for _ in range(4000):
                targets=g.update(.008,command)
                for leg,q in targets.items():
                    actual=forward(q,self.cfg["lengths"])
                    # Reconstruct the requested point from the planner virtual frame.
                    p=g.feet[leg]
                    x,y=rotate(p[0]-g.center[0],p[1]-g.center[1],-g.yaw)
                    expected=body_to_leg([x,y,p[2]],leg,self.cfg)
                    self.assertLess(math.dist(actual,expected),.001)

    def test_support_margin_before_lifting(self):
        for command in ([1,0],[-1,0],[0,1],[0,-1]):
            g=Crawl(self.cfg)
            for _ in range(1500):
                g.update(.008,command)
                if g.phase!='swing':continue
                pts=[p[:2] for k,p in g.feet.items() if k not in g.swing_legs]
                cx=sum(p[0] for p in pts)/3
                cy=sum(p[1] for p in pts)/3
                pts.sort(key=lambda p:math.atan2(p[1]-cy,p[0]-cx))
                for a,b in zip(pts,pts[1:]+pts[:1]):
                    d=((b[0]-a[0])*(g.center[1]-a[1])-(b[1]-a[1])*(g.center[0]-a[0]))/math.dist(a,b)
                    self.assertGreaterEqual(d,.005)

    def test_stop_finishes_current_step(self):
        g=Crawl(self.cfg)
        for _ in range(100):g.update(.008,[1,0])
        for _ in range(250):g.update(.008,[0,0])
        self.assertFalse(g.active)
        self.assertEqual(g.phase,"stand")
        self.assertTrue(all(abs(p[2]+self.cfg["stance_height"])<1e-9 for p in g.feet.values()))


if __name__=="__main__":unittest.main(verbosity=2)
