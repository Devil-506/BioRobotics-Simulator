import unittest,numpy as np
from main import fk
from trajectory import jacobian,damped_velocity,track
class TestTrajectory(unittest.TestCase):
    def test_jacobian(self):
        q=np.array([.3,.6]);h=1e-6
        numerical=np.column_stack([(fk(q+np.eye(2)[i]*h)-fk(q-np.eye(2)[i]*h))/(2*h) for i in range(2)])
        np.testing.assert_allclose(jacobian(q),numerical,atol=1e-6)
    def test_singularity(self):
        v=damped_velocity([0,0],[1,1]);self.assertTrue(np.isfinite(v).all());self.assertLessEqual(np.abs(v).max(),2)
    def test_tracking(self):
        r=track();self.assertLess(np.sqrt(np.mean(r[:,-1]**2)),.03)
        self.assertLessEqual(np.abs(r[:,7:9]).max(),2.00001)
