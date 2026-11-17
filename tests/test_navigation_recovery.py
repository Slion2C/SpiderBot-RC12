import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from terrain_navigation import TerrainNavigator


class NavigationRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config.json').read_text())
        self.state=SimpleNamespace(confident=True,history=[(2.,)],velocity=[0.,0.,0.],
                                   position=[0.,0.,.12],rpy=[0.,0.,0.])
        self.loco=SimpleNamespace(recovery=SimpleNamespace(state='WALK'),swings={})
        self.ranges={k:1.5 for k in ('front','front_left','front_right','left','right')}

    def test_observation_recovery_requires_clearance_hysteresis(self):
        nav=TerrainNavigator(self.cfg)
        nav.state='blocked'
        with patch.object(nav,'safe',return_value=True):
            self.assertEqual(nav.update(.1,self.ranges,self.state,self.loco),[0.,0.,0.])
            self.assertEqual(nav.update(.1,self.ranges,self.state,self.loco),[0.,0.,0.])
            self.assertGreater(nav.update(.1,self.ranges,self.state,self.loco)[0],0)
        self.assertEqual(nav.state,'cruise')

    def test_navigation_cannot_clear_locomotion_lock(self):
        nav=TerrainNavigator(self.cfg);nav.state='blocked'
        self.loco.recovery.state='SAFE_STOP'
        for _ in range(10):
            self.assertEqual(nav.update(.1,self.ranges,self.state,self.loco),[0.,0.,0.])
        self.assertEqual(nav.state,'blocked')

    def test_slow_lateral_evasion_uses_distance_before_goal_reacquisition(self):
        nav=TerrainNavigator(self.cfg)
        nav.state='evade';nav.start=[0.,0.];nav.command=[0,0,.6]
        nav.elapsed=12.;nav.next_map=100.;nav.cache={'forward':True,'left':True}
        self.state.position[1]=.05
        self.assertEqual(nav.update(.008,self.ranges,self.state,self.loco),[0,0,.6])
        self.assertEqual(nav.state,'evade')
        self.state.position[1]=.34
        nav.update(.008,self.ranges,self.state,self.loco)
        self.assertEqual(nav.state,'bypass')
        self.assertEqual(nav.update(.008,self.ranges,self.state,self.loco),[.8,0,0])

    def test_goal_uses_estimated_heading_and_stops_at_goal(self):
        nav=TerrainNavigator(dict(self.cfg,mission_goal=[1.,0.]))
        nav.cache={'turn_left':True,'turn_right':True}
        self.state.rpy[2]=math.pi/2
        self.assertLess(nav.cruise(self.state)[1],0)
        self.assertEqual(nav.cruise(self.state)[0],0)
        self.state.position[0]=.98
        self.assertEqual(nav.cruise(self.state),[0.,0.,0.])
        self.assertEqual(nav.state,'arrived')

if __name__=='__main__':unittest.main()
