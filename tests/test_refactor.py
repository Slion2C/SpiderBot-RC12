import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from kinematics import LEGS,neutral,rotate_rpy
from frames import to_local,to_body,depth_point,margin,foot_body
from state_estimator import StateEstimator
from elevation_map import ElevationMap
from body_controller import BodyController
from contact_reflex import Swing,Recovery
from gait_scheduler import GaitScheduler


class RefactorTests(unittest.TestCase):
    def setUp(self):self.cfg=json.loads((ROOT/'config.json').read_text())

    def test_combined_pose_roundtrip(self):
        for r in (-.26,0,.26):
            for p in (-.26,0,.26):
                for yaw in (-3.1,0,2.9):
                    point=[.22,-.15,-.11]
                    self.assertLess(math.dist(point,to_body(to_local(point,[.3,.2,.15],[r,p,yaw]),[.3,.2,.15],[r,p,yaw])),1e-9)

    def test_tilted_depth_reconstructs_horizontal_plane(self):
        n=self.cfg['depth_size']
        f=n/(2*math.tan(self.cfg['depth_fov']/2))
        for rpy in ([.2,-.25,1.2],[-.23,.24,-2.]):
            pos=[.1,-.1,.117]
            camera=to_local([0,0,self.cfg['depth_mast_height']],pos,rpy)
            for u,v in ((10,20),(64,64),(100,90)):
                ray=rotate_rpy([-(v+.5-n/2)/f,-(u+.5-n/2)/f,-1],rpy)
                d=-camera[2]/ray[2]
                world=to_local(depth_point(u,v,d,n,self.cfg['depth_fov'],self.cfg['depth_mast_height']),pos,rpy)
                self.assertLess(abs(world[2]),1e-9)

    def test_ground_hint_correction_is_bounded_per_step(self):
        """A wrong map reference must never move the estimate more than a fraction of a
        millimetre per 8 ms step; the slope fix relies on this being slow."""
        e=StateEstimator(self.cfg)
        anchors={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        q={k:[0,0,0] for k in LEGS}
        zero={k:0. for k in LEGS}
        contacts={k:True for k in LEGS}
        rpy=[0.,0.,0.]
        measured={k:to_body(p,[0,0,.117],rpy) for k,p in anchors.items()}
        with patch('state_estimator.foot_body',side_effect=lambda leg,*args:measured[leg]):
            e.update(0.,.008,rpy,q,zero,zero,zero,contacts)
            before=e.position[2]
            # Hint 50 mm above the true ground: the correction must stay incremental.
            e.update(.008,.008,rpy,q,zero,zero,zero,contacts,ground_hint=.05)
            self.assertLess(abs(e.position[2]-before),.0005)

    def test_contact_odometry_follows_measurement_not_plans(self):
        e=StateEstimator(self.cfg)
        anchors={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        q={k:[0,0,0] for k in LEGS}
        zero={k:0. for k in LEGS}
        contacts={k:True for k in LEGS}
        # Derive the fixture height from the config so the test does not silently depend
        # on the current stance_height value.
        z0=self.cfg['stance_height']+self.cfg['foot_radius']
        for t in range(100):
            actual=[min(t,50)*.0002,0.,z0+min(t,50)*.00004]
            rpy=[.1,-.15,.3]
            measured={k:to_body(p,actual,rpy) for k,p in anchors.items()}
            with patch('state_estimator.foot_body',side_effect=lambda leg,*args:measured[leg]):
                e.update(t*.008,.008,rpy,q,zero,zero,zero,contacts)
        self.assertLess(math.dist(e.position,actual),.0003)

    def test_body_sole_ik_includes_suspension(self):
        b=BodyController(self.cfg)
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        suspension={k:-.003 for k in LEGS}
        targets,qa=b.solve(feet,{},suspension)
        for leg in LEGS:
            actual=to_local(foot_body(leg,targets[leg],qa[leg],0.,suspension[leg],self.cfg),b.position,b.rpy)
            self.assertLess(math.dist(actual,feet[leg]),.000001)

    def test_memory_survives_occlusion_and_expires(self):
        grid=ElevationMap(self.cfg)
        grid.contact_patch(.2,.1,.03,0.)
        self.assertIsNotNone(grid.sample(.2,.1,1.))
        self.assertIsNone(grid.sample(.2,.1,6.))
        self.assertIsNone(grid.sample(.4,.1,1.))

    def test_footprint_rejects_step_edge(self):
        grid=ElevationMap(self.cfg)
        for x in range(-10,11):
            for y in range(-10,11):grid.add((x,y),.03 if x>0 else 0.,0.)
        self.assertIsNone(grid.patch(0.,0.,.1))
        self.assertIsNotNone(grid.patch(.06,0.,.1))

    def test_touchdown_stops_downward_motion(self):
        s=Swing([0,0,0],[.05,0,0],1.,.02,[0,0,1])
        for _ in range(85):s.update(.01,False,[0,0,0])
        p=s.update(.01,True,[.047,0,.009])
        self.assertTrue(s.done)
        self.assertEqual(p,[.047,0,.009])

    def test_probe_is_bounded(self):
        s=Swing([0,0,0],[.05,0,0],1.,.02,[0,0,1])
        for _ in range(220):s.update(.01,False,[0,0,0])
        self.assertTrue(s.failed)
        self.assertLess(s.probe,.025)

    def test_scheduler_obeys_liftoff_gate(self):
        s=GaitScheduler('tripod')
        self.assertFalse(s.update(.008,True,{},lambda group:False))
        self.assertEqual(s.update(.008,True,{},lambda group:True),('FL','MR','RL'))

    def test_interior_contact_does_not_shrink_convex_support(self):
        self.assertAlmostEqual(margin([[-1,-1],[1,-1],[1,1],[-1,1],[.01,0]],[0,0]),1.)

    def test_tapered_tibia_loaded_clearance(self):
        c=self.cfg['lengths'][2]
        rod=c-self.cfg['tibia_tip_clearance']
        s=self.cfg['suspension_limits'][0]
        for degree in range(50,131):
            a=math.radians(degree)
            full=(c+s-rod)*math.sin(a)+.012-.012*abs(math.cos(a))
            tip=s*math.sin(a)+.012-.004*abs(math.cos(a))
            self.assertGreater(min(full,tip),.003)


if __name__=='__main__':unittest.main()
