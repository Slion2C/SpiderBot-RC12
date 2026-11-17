import json
import math
from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from navigation import Navigator,SENSORS

class NavigationTest(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config.json').read_text())
        self.n=Navigator(self.cfg)
        self.clear={k:1.5 for k in SENSORS}

    def test_clear_path_and_braking(self):
        self.assertGreater(self.n.update(.008,self.clear)[0],0)
        blocked=dict(self.clear,front=.4,front_right=.4,right=.3)
        self.assertEqual(self.n.update(.008,blocked),[0.,0.,0.])
        self.assertEqual(self.n.state,'brake')
        for _ in range(200):cmd=self.n.update(.008,blocked)
        self.assertGreater(cmd[1],0)
        self.assertEqual(self.n.state,'turn')
        for _ in range(400):cmd=self.n.update(.008,self.clear)
        self.assertGreater(cmd[0],0)
        self.assertEqual(self.n.state,'cruise')

    def test_missing_or_nan_sensor_stops(self):
        for r in ({},dict(self.clear,front=math.nan),dict(self.clear,left=-1)):
            self.assertEqual(self.n.update(.008,r),[0.,0.,0.])

if __name__=='__main__':unittest.main()
