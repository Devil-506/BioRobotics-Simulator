import unittest
import numpy as np
from main import fk,ik,simulate

class KinematicContract(unittest.TestCase):
    def test_both_branches(self):
        for target in [(1.2,.3),(-.7,.6),(.5,-.4)]:
            up=ik(*target,elbow='up');down=ik(*target,elbow='down')
            self.assertGreater(up[1],0);self.assertLess(down[1],0)
            np.testing.assert_allclose(fk(up),target,atol=1e-10)
            np.testing.assert_allclose(fk(down),target,atol=1e-10)
    def test_unreachable(self):
        for target in [(0,0),(2,0),(float('nan'),1)]:
            with self.assertRaises(ValueError):ik(*target)
    def test_invalid_links(self):
        for links in [(0,1),(-1,1),(float('inf'),1)]:
            with self.assertRaises(ValueError):fk((0,0),links)
            with self.assertRaises(ValueError):ik(1,0,links)
    def test_simulation_limits(self):
        for kwargs in [{'dt':1e-12},{'target':float('nan')},{'seconds':float('inf')},{'dt':0}]:
            with self.assertRaises(ValueError):simulate(**kwargs)
    def test_finite_nominal(self):
        for controller in ['pid','fuzzy']:
            self.assertTrue(np.isfinite(simulate(controller)).all())
