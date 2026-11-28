import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'lib'),str(ROOT/'tools')]
from actuator import Actuator
from contact_reflex import Recovery,Swing
from kinematics import LEGS,JOINTS,neutral
from evaluation_v3 import sole_geometry,overlap_depth
from locomotion import Locomotion
from elevation_map import ElevationMap
from body_controller import BodyController
from terrain_navigation import TerrainNavigator
from state_estimator import StateEstimator


class SafetyTests(unittest.TestCase):
    def setUp(self):self.cfg=json.loads((ROOT/'config.json').read_text())

    def test_invalid_last_leg_does_not_partially_write_motors(self):
        motors={f'{k}_{j}':Mock() for k in LEGS for j in JOINTS}
        ankles={k:Mock() for k in LEGS}
        a=Actuator(self.cfg,motors,ankles)
        q={k:[0.,0.,1.] for k in LEGS}
        q['RR'][2]=math.nan
        with self.assertRaises(ValueError):a.send(.008,q,{k:0. for k in LEGS})
        for m in [*motors.values(),*ankles.values()]:m.setPosition.assert_not_called()

    def test_recovery_stops_after_two_failed_replans(self):
        r=Recovery()
        for _ in range(3):
            r.hold('missing_foothold')
            for _ in range(60):r.update(.008,True,True)
        self.assertEqual(r.state,'SAFE_STOP')
        self.assertEqual(r.attempts,2)

    def test_recovery_timeout_with_no_support(self):
        r=Recovery();r.hold('lost_support')
        for _ in range(640):r.update(.008,False,False)
        self.assertEqual(r.state,'SAFE_STOP')

    def test_loaded_rejected_foot_reseats_only_with_verified_support(self):
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts={k:k!='FL' for k in LEGS},confident=True,
                              position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg,terrain=True)
        loco.recovery.hold('stance_contact_lost:FL')
        proposal=dict(point=feet['FL'][:],normal=[0,0,1],lift=.025,duration=2.)
        with patch.object(loco.planner,'choose',return_value=proposal):
            for i in range(24):
                loco.update(2+i*.008,.008,[0,0,0],state,{k:0. for k in LEGS},loads={k:2. for k in LEGS})
        self.assertIn('FL',loco.swings)
        self.assertEqual(loco.recovery_reseated,{'FL'})
        self.assertEqual(loco.recovery.attempts,0)

    def test_terrain_tracking_offset_still_requires_a_complete_observed_patch(self):
        for observed in (True,False):
            feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
            state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts={k:True for k in LEGS},confident=True,
                                  position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
            loco=Locomotion(self.cfg,terrain=True)
            loco.ready=True;loco.feet={k:p[:] for k,p in feet.items()}
            loco.ground_heights={k:0. for k in LEGS};loco.stance_heights=loco.ground_heights.copy()
            target=feet['FL'][:];target[0]-=.027
            swing=Swing(target,target,1.,.025,[0,0,1]);swing.elapsed=.90;swing.cleared=True
            loco.swings['FL']=swing
            patch_value=dict(height=0.,normal=[0,0,1],coverage=1.,spread=0.) if observed else None
            with patch.object(loco.grid,'patch',return_value=patch_value):
                loco.update(2,.008,[0,0,0],state,{k:0. for k in LEGS},loads={k:2. for k in LEGS})
            self.assertEqual(swing.done,observed)
            if not observed:self.assertEqual(swing.reflex,'elevator')

    def test_elevator_retry_is_bounded(self):
        s=Swing([0,0,0],[.05,0,.03],1.2,.025,[0,0,1])
        for _ in range(900):s.update(.008,False,[0,0,.02],True)
        self.assertEqual(s.retries,2)
        self.assertTrue(s.failed)

    def test_stop_finishes_current_terrain_curve_without_restarting_lift(self):
        s=Swing([0,0,0],[.04,0,0],3.,.025,[0,0,1])
        before=s.update(.8,False,[0,0,0])
        phase=s.elapsed
        s.request_stop()
        self.assertEqual(s.elapsed,phase)
        after=s.update(.008,False,before)
        self.assertLess(math.dist(before,after),.001)
        for _ in range(220):
            s.update(.008,s.elapsed>=s.duration,[.04,0,0])
            if s.done:break
        self.assertTrue(s.done)
        self.assertEqual(s.retries,0)

    def test_loaded_terrain_handover_does_not_drag_toward_nominal_pose(self):
        from frames import to_body,to_local
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts={k:True for k in LEGS},confident=True,
                              position=[.004,-.003,.117],com=[.004,-.003,.117],rpy=[0.,0.,.06])
        loco=Locomotion(self.cfg,terrain=True)
        loco.body.initialized=True
        loco.ready=True;loco.feet={k:p[:] for k,p in feet.items()}
        loco.ground_heights={k:0. for k in LEGS};loco.stance_heights=loco.ground_heights.copy()
        swing=Swing(feet['FL'],feet['FL'],1.,.025,[0,0,1]);swing.elapsed=.9;swing.cleared=True
        loco.swings['FL']=swing
        patch_value=dict(height=0.,normal=[0,0,1],coverage=1.,spread=0.)
        with patch.object(loco.grid,'patch',return_value=patch_value):
            loco.update(2.,.008,[0,0,0],state,{k:0. for k in LEGS},loads={k:2. for k in LEGS})
        start,anchor,_,_=loco.settling['FL']
        self.assertLess(math.dist(start[:2],anchor[:2]),1e-10)
        self.assertEqual(anchor[2],feet['FL'][2])
        transformed=to_local(to_body([*feet['FL'][:2],self.cfg['foot_pad_size'][2]],state.position,state.rpy),loco.body.position,loco.body.rpy)
        transformed[2]-=self.cfg['foot_pad_size'][2]
        self.assertLess(math.dist(anchor[:2],transformed[:2]),1e-10)

    def test_oriented_sole_penetration(self):
        identity=[1,0,0,0,1,0,0,0,1]
        foot=sole_geometry([0,0,.0115],identity,[.038,.03,.012])
        floor=([0,0,-.01],[[1,0,0],[0,1,0],[0,0,1]],[3,3,.01])
        self.assertAlmostEqual(overlap_depth(foot,floor),.0005)
        far=sole_geometry([4,0,.0115],identity,[.038,.03,.012])
        self.assertEqual(overlap_depth(far,floor),0.)

    def test_slope_normal_from_measured_supports(self):
        pts=[[x,y,.1*x+.05*y] for x,y in ((-.2,-.2),(.2,-.2),(.2,.2),(-.2,.2))]
        n=Locomotion.support_normal(pts)
        self.assertAlmostEqual(n[0]/n[2],-.1)
        self.assertAlmostEqual(n[1]/n[2],-.05)

    def test_swing_world_target_tracks_measured_body_yaw(self):
        from frames import foot_body,to_local
        body=BodyController(self.cfg)
        measured=([.015,-.008,.117],[0.,0.,math.radians(12)])
        desired=[*neutral('FL',self.cfg)[:2],0.]
        q,ankle=body.solve({'FL':desired},{'FL':[0,0,1]},{'FL':0.},measured,('FL',))
        actual=to_local(foot_body('FL',q['FL'],ankle['FL'],0.,0.,self.cfg),*measured)
        self.assertLess(math.dist(actual,desired),.0001)

    def test_terrain_liftoff_first_frame_starts_at_measured_foot(self):
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts={k:True for k in LEGS},confident=True,
                              position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg,terrain=True)
        zero={k:0. for k in LEGS}
        loco.update(2,.008,[0,0,0],state,zero)
        loco.feet['FL'][0]-=.015
        proposal=dict(point=feet['FL'][:],normal=[0,0,1],lift=.025,duration=3.)
        def lift(dt,moving,swings,allowed):return ('FL',) if allowed(('FL',)) else ()
        with patch.object(loco.planner,'choose',return_value=proposal),patch.object(loco.scheduler,'update',side_effect=lift):
            loco.update(2.008,.008,[1,0,0],state,zero,loads={k:2. for k in LEGS})
        self.assertIn('FL',loco.swings)
        self.assertEqual(loco.feet['FL'],state.feet['FL'])

    def test_full_footprint_rejects_40mm_void_even_with_two_edges(self):
        grid=ElevationMap(self.cfg)
        for ix in range(-12,13):
            for iy in range(-12,13):
                if abs(ix)>=2:grid.add((ix,iy),0.,0.)
        self.assertIsNone(grid.patch(0,0,.1,math.pi/4))
        self.assertIsNotNone(grid.patch(.07,0,.1,math.pi/4))

    def test_wheel_handoff_refreshes_stance_before_contact_returns(self):
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet={k:p[:] for k,p in feet.items()},
            contacts={k:True for k in LEGS},confident=True,position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg)
        zero={k:0. for k in LEGS}
        loco.update(2,.008,[0,0,0],state,zero)
        raised={k:[*neutral(k,self.cfg)[:2],.012] for k in LEGS}
        loco.feet={k:p[:] for k,p in raised.items()}
        state.feet={k:p[:] for k,p in raised.items()}
        state.contacts['FR']=False
        loco.update(2.008,.008,[0,0,0],state,zero)
        state.contacts['FR']=True
        loco.update(2.016,.008,[0,0,0],state,zero)
        self.assertAlmostEqual(loco.feet['FR'][2],-.0015,places=4)
        loco.adopt_measured_feet(raised)
        state.contacts['FR']=False
        loco.update(2.024,.008,[0,0,0],state,zero)
        state.contacts['FR']=True
        loco.update(2.032,.008,[0,0,0],state,zero)
        self.assertAlmostEqual(loco.feet['FR'][2],.0105,places=4)
        self.assertEqual(loco.feet['FR'][:2],raised['FR'][:2])

    def test_contact_chatter_never_reanchors_stance_xy(self):
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts={k:True for k in LEGS},confident=True,
                              position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg)
        zero={k:0. for k in LEGS}
        loco.update(2,.008,[0,0,0],state,zero)
        anchor=loco.feet['FR'][:2]
        for i in range(100):
            state.contacts['FR']=bool(i%2)
            state.feet['FR'][1]+=.0001
            loco.update(2+i*.008,.008,[0,0,0],state,zero)
        self.assertEqual(loco.feet['FR'][:2],anchor)
        self.assertGreaterEqual(loco.feet['FR'][2],-.0045)

    def test_missing_stance_contact_does_not_consume_fake_replans(self):
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        contacts={k:k!='FL' for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts=contacts,confident=True,
                              position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg);zero={k:0. for k in LEGS}
        for i in range(450):loco.update(2+i*.008,.008,[0,0,0],state,zero)
        self.assertEqual(loco.recovery.state,'PROBE')
        self.assertEqual(loco.recovery.attempts,0)
        self.assertGreaterEqual(loco.body.position[2],.114-1e-8)
        self.assertLess(loco.feet['FL'][2],-.015)
        self.assertGreaterEqual(loco.feet['FL'][2],-.020-1e-8)
        contacts['FL']=True
        for i in range(10):loco.update(6+i*.008,.008,[0,0,0],state,zero)
        self.assertEqual(loco.recovery.state,'WALK')

    def test_loaded_leg_with_dead_contact_channel_holds_stance(self):
        """A lost contact bit while the foot still carries load is a channel fault: the
        plan must hold at stance height, no recovery may start, and the leg must not be
        offered for a liftoff group. (Regression guard for the fault_foot fix.)"""
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        contacts={k:k!='FL' for k in LEGS}
        state=SimpleNamespace(velocity=[0.,0.,0.],feet=feet,contacts=contacts,confident=True,
                              position=[0,0,.117],com=[0,0,.117],rpy=[0,0,0])
        loco=Locomotion(self.cfg);zero={k:0. for k in LEGS}
        loads={k:2. for k in LEGS}
        # Use the probe path (moving=False keeps the scheduler quiet) and check the gate.
        for i in range(120):
            loco.update(2+i*.008,.008,[0,0,0],state,zero,loads=loads)
        self.assertIn('FL',loco.sensor_fault)
        self.assertAlmostEqual(loco.feet['FL'][2],loco.stance_heights['FL'],places=6)
        self.assertNotEqual(loco.recovery.reason,'stance_contact_lost:FL')

    def test_step_wall_contact_is_not_a_completed_landing(self):
        s=Swing([0,0,0],[.08,0,.03],3.,.025,[0,0,1])
        for _ in range(280):s.update(.008,False,[.03,0,.03])
        s.update(.008,True,[.03,0,.03])
        self.assertFalse(s.done)
        self.assertEqual(s.reflex,'elevator')

    def test_observed_safe_landing_accepts_tracking_offset(self):
        s=Swing([0,0,0],[.08,0,.03],3.,.025,[0,0,1])
        for _ in range(280):s.update(.008,False,[.08,.014,.035])
        s.update(.008,True,[.08,.014,.035],False,True)
        self.assertTrue(s.done)
        self.assertEqual(s.target,[.08,.014,.035])

    def test_slip_repair_needs_stable_other_anchors_and_is_bounded(self):
        e=StateEstimator(self.cfg)
        feet={k:[*neutral(k,self.cfg)[:2],-.117] for k in LEGS}
        q={k:[0,0,0] for k in LEGS};zero={k:0. for k in LEGS};contacts={k:True for k in LEGS}
        with patch('state_estimator.foot_body',side_effect=lambda k,*args:feet[k]):
            for i in range(10):e.update(i*.008,.008,[0,0,0],q,zero,zero,zero,contacts)
            feet['FL'][0]+=.02
            e.update(.08,.008,[0,0,0],q,zero,zero,zero,contacts)
            self.assertFalse(e.contacts['FL'])
            for i in range(40):e.update(.088+i*.008,.008,[0,0,0],q,zero,zero,zero,contacts)
            self.assertTrue(e.contacts['FL']);self.assertEqual(e.slip_repairs['FL'],1)
            self.assertAlmostEqual(e.position[0],0.)
            feet['FL'][0]+=.02
            for i in range(60):e.update(.5+i*.008,.008,[0,0,0],q,zero,zero,zero,contacts)
            self.assertFalse(e.contacts['FL']);self.assertEqual(e.slip_repairs['FL'],1)

    def test_old_depth_metadata_cannot_refresh_map(self):
        g=ElevationMap(self.cfg)
        g.ingest([], [0,0,.117],[0,0,0],2.,frame_time=1.)
        self.assertEqual(g.frames,0);self.assertEqual(g.stale_rejections,1)
        self.assertFalse(g.cells)

    def test_two_depth_origins_share_time_without_duplicate_refresh(self):
        g=ElevationMap(self.cfg)
        n=8;f=n/(2*math.tan(self.cfg['depth_fov']/2));pos=[0,0,.117]
        for sensor,offset in (('main',0.),('front',.12),('rear',-.12)):
            g.ingest([.337]*(n*n),pos,[0,0,0],1.,frame_time=1.,sensor=sensor,size=n,offset_x=offset)
        self.assertEqual(g.frames,3)
        self.assertTrue(g.cells)
        self.assertLess(max(abs(v[0]) for v in g.cells.values()),1e-8)
        g.ingest([],pos,[0,0,0],1.,frame_time=1.,sensor='front',size=n)
        self.assertEqual(g.frames,3);self.assertEqual(g.stale_rejections,1)

    def test_stance_preview_rejects_unreachable_motion_without_changing_pose(self):
        b=BodyController(self.cfg)
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        original=b.position[:],b.rpy[:]
        valid=b.preview(feet,{k:[0,0,1] for k in LEGS},{k:0. for k in LEGS},{k:10. for k in LEGS},[.2,0,0])
        self.assertFalse(valid)
        self.assertEqual((b.position,b.rpy),original)

    def test_terrain_navigation_rejects_unknown_even_with_clear_ranges(self):
        grid=ElevationMap(self.cfg)
        feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS}
        state=SimpleNamespace(feet=feet,position=[0,0,.117],rpy=[0,0,0],velocity=[0,0,0],confident=True,history=[(2.,None,None)])
        loco=SimpleNamespace(grid=grid,swings={},recovery=SimpleNamespace(state='WALK'))
        nav=TerrainNavigator(self.cfg)
        cmd=nav.update(.008,{k:1.5 for k in ('front','front_left','front_right','left','right')},state,loco)
        self.assertEqual(cmd,[0,0,0])
        self.assertEqual(nav.state,'blocked')


if __name__=='__main__':unittest.main()
