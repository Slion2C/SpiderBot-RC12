import unittest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lib'))
from action_controller import ActionController

class ActionTests(unittest.TestCase):
    def test_crouch_holds_until_stand(self):
        a=ActionController();a.request('crouch');values=[]
        for _ in range(300):values.append(a.update(.008))
        self.assertFalse(a.active);self.assertTrue(a.completed)
        self.assertAlmostEqual(values[-1],-.025,places=9);self.assertGreaterEqual(min(values),-.025)
        a.request('stand')
        for _ in range(200):a.update(.008)
        self.assertAlmostEqual(a.offset,0.)
    def test_hop_has_compress_and_extend_phases(self):
        a=ActionController();a.request('hop');values=[]
        for _ in range(400):values.append(a.update(.008))
        self.assertLess(min(values),-.02);self.assertGreater(max(values),.02)
        self.assertFalse(a.active)
    def test_unknown_action_rejected(self):
        with self.assertRaises(ValueError):ActionController().request('flip')
