import unittest,numpy as np
from main import fk,ik,simulate,fuzzy
class TestRobotics(unittest.TestCase):
    def test_roundtrip(self):
        p=fk((.3,.7));np.testing.assert_allclose(fk(ik(*p)),p,atol=1e-8)
    def test_unreachable(self):
        with self.assertRaises(ValueError):ik(4,0)
    def test_controllers(self):
        for c in ['pid','fuzzy']:self.assertLess(abs(simulate(c)[-1,1]-1),.2)
    def test_neutral(self):self.assertEqual(fuzzy(0,0),0)
