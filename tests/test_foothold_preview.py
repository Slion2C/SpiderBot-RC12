"""Candidate ranking and future support workspace regression tests."""
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from foothold_planner import FootholdPlanner
from kinematics import neutral


class FlatGrid:
    def __init__(self,center):self.center=center
    def patch(self,x,y,now,heading):
        spread=.001 if math.dist([x,y],self.center[:2])<.001 else 0.
        return dict(height=0.,normal=[0,0,1],coverage=1.,spread=spread)
    def sample(self,x,y,now):return (0.,)


class FootholdPreviewTests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config.json').read_text())
        self.p=[*neutral('FL',self.cfg)[:2],0.]
        self.planner=FootholdPlanner(self.cfg,FlatGrid(self.p))

    def test_distance_penalty_survives_swing_prediction(self):
        result=self.planner.choose('FL',self.p,self.p,[0,0,.117],[0,0,0],1.,True)
        self.assertIsNotNone(result)
        self.assertEqual(result['point'],self.p)

    def test_next_support_phase_rejects_unreachable_future_body(self):
        # All current/swing targets are reachable; only the extended support
        # horizon moves the body outside this mock's reachable workspace.
        def reachable(point,*args):
            if point[0]<-.15:raise ValueError('future unreachable')
            return [0.,0.,1.]
        with patch('foothold_planner.inverse',side_effect=reachable),patch('foothold_planner.body_to_leg',side_effect=lambda p,*args:p):
            short=self.planner.choose('FL',self.p,self.p,[0,0,.117],[0,0,0],1.,True,[.1,0,0],1.,0.)
            long=self.planner.choose('FL',self.p,self.p,[0,0,.117],[0,0,0],1.,True,[.1,0,0],1.,5.)
        self.assertIsNotNone(short)
        self.assertIsNone(long)


if __name__=='__main__':unittest.main()
