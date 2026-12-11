import unittest,math
from validation import evaluate
class TestControlSweep(unittest.TestCase):
    def test_sweep(self):
        r=evaluate();self.assertEqual(len(r['controller_runs']),16);self.assertEqual(r['kinematic_roundtrips'],81);self.assertLess(r['max_kinematic_error'],1e-8)
        for case in r['controller_runs']:
            self.assertTrue(math.isfinite(case['rmse_rad']))
            self.assertLessEqual(case['peak_abs_torque'],5.000001)
