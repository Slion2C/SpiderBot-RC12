import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from speed_manager import MotionCommand,SpeedManager
from action_controller import ActionController
from gait_scheduler import GaitScheduler
from kinematics import LEGS,neutral
from locomotion import Locomotion
from elevation_map import ElevationMap
from frames import depth_point,to_local


class RC12Tests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config.json').read_text())
        self.state=SimpleNamespace(position=[0.,0.,.117],rpy=[0.,0.,0.],
            contacts={k:True for k in LEGS},confident=True,velocity=[0.,0.,0.],
            feet={k:[*neutral(k,self.cfg)[:2],0.] for k in LEGS},com=[0.,0.,.117])

    def test_si_command_rejects_nonfinite(self):
        for key in ('vx','vy','wz','target_height'):
            with self.assertRaises(ValueError):MotionCommand(**{key:math.nan})

    def test_si_stop_does_not_start_swing(self):
        loco=Locomotion(self.cfg)
        loco.update(2.,.008,MotionCommand(.05,stop_requested=True),self.state,{k:0. for k in LEGS})
        self.assertFalse(loco.swings)
        self.assertEqual(loco.body.velocity,[0.,0.,0.])

    def test_velocity_feedback_has_startup_grace_then_two_cycles(self):
        g=SpeedManager(self.cfg);c=MotionCommand(.05)
        for _ in range(30):g.update(.1,c,[0.,0.,0.],[0.,0.,0.],1.6,'tripod')
        self.assertFalse(g.should_safe_stop)
        for _ in range(30):g.update(.1,c,[0.,0.,0.],[0.,0.,0.],1.6,'tripod')
        self.assertTrue(g.should_safe_stop)
        self.assertLess(g.stride_scale,1.)

    def test_sideways_motion_does_not_count_as_forward_progress(self):
        g=SpeedManager(self.cfg);c=MotionCommand(.05)
        for _ in range(65):g.update(.1,c,[0.,.05,0.],[0.,0.,0.],1.6,'tripod')
        self.assertTrue(g.should_safe_stop)

    def test_world_velocity_rotates_to_body_command(self):
        g=SpeedManager(self.cfg)
        for _ in range(65):g.update(.1,MotionCommand(.05),[0.,.05,0.],[0.,0.,math.pi/2],1.6,'tripod')
        self.assertFalse(g.should_safe_stop)
        self.assertAlmostEqual(g.status['estimated_speed_m_s'],.05)

    def test_operator_stop_resets_stall_window(self):
        g=SpeedManager(self.cfg)
        for _ in range(65):g.update(.1,MotionCommand(.05),[0,0,0],[0,0,0],1.6,'tripod')
        g.update(.1,MotionCommand(),[0,0,0],[0,0,0],1.6,'tripod')
        self.assertFalse(g.should_safe_stop)
        self.assertEqual(g.stride_scale,1.)

    def test_reversal_restarts_feedback_grace(self):
        g=SpeedManager(self.cfg)
        for _ in range(40):g.update(.1,MotionCommand(.06),[.06,0,0],[0,0,0],1.6,'tripod')
        for _ in range(20):g.update(.1,MotionCommand(-.06),[0,0,0],[0,0,0],1.6,'tripod')
        self.assertFalse(g.should_safe_stop)
        for _ in range(20):g.update(.1,MotionCommand(-.06),[-.06,0,0],[0,0,0],1.6,'tripod')
        self.assertFalse(g.should_safe_stop)

    def test_speed_stop_waits_for_swing_touchdown(self):
        from contact_reflex import Swing
        loco=Locomotion(self.cfg)
        loco.update(2.,.008,[0,0,0],self.state,{k:0. for k in LEGS})
        p=self.state.feet['FL'][:]
        loco.swings['FL']=Swing(p,p,1.,.006,[0,0,1])
        self.state.contacts['FL']=False
        loco.speed_stop_started=2.
        loco.update(2.008,.008,[1,0,0],self.state,{k:0. for k in LEGS})
        self.assertNotEqual(loco.recovery.state,'SAFE_STOP')
        self.assertEqual(tuple(loco.swings),('FL',))
        loco.swings.clear();self.state.contacts['FL']=True
        loco.update(2.016,.008,[1,0,0],self.state,{k:0. for k in LEGS})
        self.assertEqual(loco.recovery.state,'SAFE_STOP')

    def test_jump_preflight_requires_six_contacts(self):
        loco=Locomotion(self.cfg);loco.measured_state=self.state
        loco.last_good={k:[0.,0.,1.] for k in LEGS}
        self.state.contacts['FL']=False
        self.assertFalse(loco.request_action('airborne_jump_experimental'))

    def test_jump_preflight_rejects_workspace_without_pose_change(self):
        loco=Locomotion(self.cfg)
        loco.update(2.,.008,[0,0,0],self.state,{k:0. for k in LEGS})
        before=loco.body.position[:]
        with patch.object(loco.body,'solve',side_effect=ValueError('unreachable')):
            self.assertFalse(loco.request_action('airborne_jump_experimental'))
        self.assertEqual(loco.body.position,before)

    def test_speed_stop_has_bounded_touchdown_timeout(self):
        from contact_reflex import Swing
        loco=Locomotion(self.cfg)
        loco.update(2.,.008,[0,0,0],self.state,{k:0. for k in LEGS})
        p=self.state.feet['FL'][:]
        loco.swings['FL']=Swing(p,p,4.,.006,[0,0,1])
        self.state.contacts['FL']=False;loco.speed_stop_started=2.
        loco.update(4.008,.008,[1,0,0],self.state,{k:0. for k in LEGS})
        self.assertEqual(loco.recovery.state,'SAFE_STOP')
        self.assertEqual(loco.recovery.reason,'speed_stop_touchdown_timeout')

    def test_pose_rejects_tilt_and_lost_contacts(self):
        a=ActionController(self.cfg);self.state.rpy[0]=.2
        self.assertFalse(a.request('body_hop',self.state))
        self.state.rpy[0]=0.
        self.state.contacts={k:False for k in LEGS}
        self.assertFalse(a.request('crouch',self.state))

    def test_action_cannot_interrupt_active_action(self):
        a=ActionController(self.cfg);self.assertTrue(a.request('crouch',self.state))
        self.assertFalse(a.request('body_hop',self.state))

    def test_airborne_action_does_not_pass_without_flight(self):
        a=ActionController(self.cfg);a.request('airborne_jump_experimental',self.state)
        for _ in range(500):a.update(.008,self.state)
        self.assertFalse(a.completed)
        self.assertEqual(a.failure,'flight_under_100ms')

    def test_terrain_action_requires_terrain_and_finishes_only_after_event(self):
        a=ActionController(self.cfg)
        self.assertFalse(a.request('step_up',self.state,False))
        self.assertTrue(a.request('step_up',self.state,True))
        a.update(.1,self.state);self.assertEqual(a.travel_command(),[1.,0.,0.])
        self.state.position[2]+=.03
        for p in self.state.feet.values():p[2]+=.03
        for _ in range(20):a.update(.1,self.state)
        self.assertTrue(a.completed)
        self.assertEqual(a.travel_command(),[0.,0.,0.])

    def test_flat_duty_cannot_be_made_unsafe(self):
        with self.assertRaises(ValueError):GaitScheduler('wave',duties={'wave':.5})

    def test_unknown_forward_corridor_does_not_promote_wave(self):
        loco=Locomotion(self.cfg,terrain=True);loco.flat_since=2.;loco.grid.frames=20
        def terrain(x,y,*args):
            if x>.3:return None
            return dict(height=0.,coverage=1.,spread=0.,normal=[0,0,1])
        with patch.object(loco.grid,'patch',side_effect=terrain):
            loco.update(10.,.008,[1,0,0],self.state,{k:0. for k in LEGS})
        self.assertFalse(loco.corridor_known)
        self.assertEqual(loco.scheduler.requested,'wave')

    def test_slow_adaptive_ripple_downgrades_before_second_failure(self):
        loco=Locomotion(self.cfg,terrain=True);loco.grid.frames=20
        loco.scheduler.mode=loco.scheduler.requested='ripple'
        loco.speed_manager.mode='ripple';loco.speed_manager.cycles_failed=1
        with patch.object(loco.grid,'patch',return_value=dict(height=.006,coverage=1.,spread=0.,normal=[0,0,1])):
            loco.update(10.,.008,[1,0,0],self.state,{k:0. for k in LEGS})
        self.assertEqual(loco.scheduler.requested,'wave')
        self.assertGreater(loco.ripple_inhibit_until,10.)

    def test_retry_clears_speed_lock_without_moving_body(self):
        loco=Locomotion(self.cfg);loco.measured_state=self.state
        loco.recovery.state='SAFE_STOP';loco.speed_manager.cycles_failed=2
        before=loco.body.position[:]
        self.assertTrue(loco.request_action('recovery'))
        self.assertEqual(loco.recovery.state,'WALK')
        self.assertEqual(loco.speed_manager.cycles_failed,0)
        self.assertEqual(loco.body.position,before)

    def test_cached_depth_projection_matches_rigid_transform(self):
        cfg=dict(self.cfg,depth_size=16)
        grid=ElevationMap(cfg);pos=[.1,-.08,.117];rpy=[.2,-.14,.5]
        grid.ingest([.32]*256,pos,rpy,1.)
        for v in range(16):
            for u in range(16):
                p=depth_point(u,v,.32,16,cfg['depth_fov'],cfg['depth_mast_height'])
                world=to_local(p,pos,rpy)
                if grid.key(*world[:2]) not in grid.cells:continue
                cell=grid.cells[grid.key(*world[:2])]
                # Points are on a transformed plane; bins may fuse neighbours.
                self.assertLess(abs(world[2]-cell[0]),.004)


if __name__=='__main__':unittest.main()
