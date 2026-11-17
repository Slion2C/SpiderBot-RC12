import json
import math
from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from terrain import DepthMap,TerrainCrawl,hull
from kinematics import LEGS

class TerrainTests(unittest.TestCase):
    def setUp(self):self.cfg=json.loads((ROOT/'config.json').read_text())

    def test_depth_plane_reconstruction(self):
        m=DepthMap(self.cfg)
        d=self.cfg['stance_height']+self.cfg['foot_radius']+self.cfg['depth_mast_height']
        n=self.cfg['depth_size']
        m.ingest([d]*(n*n),[0,0],0,self.cfg['stance_height']+self.cfg['foot_radius'])
        h=m.height(.22,.15)
        self.assertIsNotNone(h)
        self.assertLess(abs(h[0]),1e-6)

    def test_unknown_ground_blocks_motion(self):
        g=TerrainCrawl(self.cfg)
        g.depth.frames=1
        g.update(.008,[1,0,0])
        self.assertFalse(g.active)
        self.assertEqual(g.blocked,'no_safe_foothold')

    def test_wave_keeps_five_planned_supports(self):
        g=TerrainCrawl(self.cfg)
        g.depth.samples=[(x*.01,y*.01,0.) for x in range(-100,101) for y in range(-40,41)]
        g.depth.frames=1
        for _ in range(500):
            g.update(.008,[1,0,0])
            if g.active:self.assertEqual(len(g.swing_legs),1)

    def test_hull_excludes_interior(self):
        self.assertEqual(len(hull([[0,0],[1,0],[1,1],[0,1],[.5,.5]])),4)

    def test_lost_support_stops_without_restarting_body_shifts(self):
        g=TerrainCrawl(self.cfg)
        g.depth.samples=[(x*.01,y*.01,0.) for x in range(-50,51) for y in range(-40,41)]
        g.depth.frames=1
        g.contacts={k:False for k in LEGS}
        for _ in range(600):g.update(.008,[1,0,0])
        self.assertTrue(g.halted)
        self.assertEqual(g.blocked,'insufficient_support')
        frozen=(g.center[:],g.nominal[:],g.steps)
        for _ in range(500):g.update(.008,[1,0,0])
        self.assertEqual((g.center,g.nominal,g.steps),frozen)

if __name__=='__main__':unittest.main()
