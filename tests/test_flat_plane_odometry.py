import json
import math
import sys
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from state_estimator import StateEstimator
from frames import foot_body
from kinematics import LEGS


class FlatPlaneOdometryTests(unittest.TestCase):
    def test_loaded_pad_rocking_keeps_one_measured_plane(self):
        cfg=json.loads((ROOT/'config.json').read_text())
        est=StateEstimator(cfg,known_flat=True)
        q={k:[0.,-.2,1.1] for k in LEGS}
        ankles={k:-.9 for k in LEGS};zero={k:0. for k in LEGS}
        contact={k:True for k in LEGS}
        initial_truth=None;initial_estimate=None
        for i in range(240):
            roll=.18*math.sin(i*.06)
            rolls={k:roll for k in LEGS}
            relative_z=foot_body('FL',q['FL'],ankles['FL'],roll,0,cfg)[2]
            truth=-relative_z+abs(math.sin(roll))*cfg['foot_pad_size'][1]/2
            est.update(2+i*.008,.008,[0,0,0],q,ankles,rolls,zero,contact)
            if est.flat_plane is not None:
                if initial_truth is None:initial_truth,initial_estimate=truth,est.position[2]
                self.assertAlmostEqual(est.position[2]-initial_estimate,truth-initial_truth,places=8)

    def test_terrain_mode_does_not_enable_a_flat_plane(self):
        cfg=json.loads((ROOT/'config.json').read_text())
        self.assertFalse(StateEstimator(cfg).known_flat)
        self.assertIsNone(StateEstimator(cfg).flat_plane)

if __name__=='__main__':unittest.main()
