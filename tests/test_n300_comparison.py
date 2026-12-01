"""Comparison math, clock discontinuities and common initialization checks."""

import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from n300_imu.comparison import AhrsEKF, SuhIKF, SuhCovariance, Comparison
from n300_imu.eskf import AttitudeESKF, Estimator, rotation
from n300_imu.timing import LinkTiming
from tests.test_n300_imu import sample_at


class ComparisonTests(unittest.TestCase):
    def baseline(self):
        f=AttitudeESKF(); f.initialize([0,0,9.80665], [0,0,0]); return f

    def test_suh_covariance_matches_independent_scalar_equations(self):
        c=SuhCovariance()
        c.residuals.clear()
        c.residuals.extend([np.array([2.,0,0]),np.array([0,1.,0]),np.array([0,0,.2])])
        Q=c.estimate(np.eye(3)*.1)
        np.testing.assert_allclose(Q, np.diag([4/3-.1,1/3-.1,0]),atol=1e-12)
        self.assertTrue(c.active)
        for _ in range(6):
            c.residuals.append(np.zeros(3)); Q=c.estimate(np.eye(3)*.1)
        self.assertFalse(c.active); np.testing.assert_array_equal(Q,np.zeros((3,3)))

    def test_common_initialization_and_epoch_reset(self):
        e=Estimator(calibration_seconds=.04); c=Comparison()
        for i in range(50):
            d=e.update(sample_at(2*i,gyro=(.1,-.15,.2)))
            first=d['ready'] and c.filters is None
            c.update(d,e.filter)
            if first:
                for a in d['algorithms'].values():
                    np.testing.assert_allclose(a['quat_wxyz'],d['quat_wxyz'])
                    np.testing.assert_allclose(a['bias_rad_s'],d['bias_rad_s'])
        self.assertTrue(d['ready'])
        d=e.update(sample_at(10000));c.update(d,e.filter)
        self.assertFalse(d['ready']); self.assertEqual(d['algorithms'],{})

    def test_filters_track_independent_three_axis_reference(self):
        b=self.baseline(); filters=[AhrsEKF(b),SuhIKF(b)]
        truth=Rotation.identity()
        for i in range(1500):
            w=np.array([.15*np.sin(i*.004),.1*np.cos(i*.003),.2])
            truth=truth*Rotation.from_rotvec(w*.002)
            acc=truth.inv().apply([0,0,9.80665])
            for f in filters:f.update(w,acc,.002)
        for f in filters:
            error=(Rotation.from_matrix(rotation(f.q)).inv()*truth).magnitude()
            self.assertLess(np.degrees(error),.01)
            self.assertGreater(np.linalg.eigvalsh((f.P+f.P.T)/2).min(),-1e-10)
            self.assertAlmostEqual(np.linalg.norm(f.q),1,places=12)

    def test_ahrs_bias_is_frozen_and_yaw_is_unobserved(self):
        b=self.baseline(); a=AhrsEKF(b); s=SuhIKF(b)
        for _ in range(1000):
            for f in (a,s):f.update(np.array([0.,0.,.1]),np.array([0.,0.,9.80665]),.002)
        for f in (a,s):
            self.assertAlmostEqual(Rotation.from_matrix(rotation(f.q)).as_rotvec()[2],.2,places=5)
        np.testing.assert_array_equal(a.bias,[0,0,0])

    def test_high_rate_full_rotations_keep_frame_and_quaternion_consistent(self):
        b=self.baseline();f=SuhIKF(b);truth=Rotation.identity()
        for i in range(1500):
            w=np.radians([600*np.sin(i*.013),950*np.cos(i*.011),400*np.sin(i*.007)])
            truth=truth*Rotation.from_rotvec(w*.002)
            acc=truth.inv().apply([0,0,9.80665]);f.update(w,acc,.002)
        self.assertLess((Rotation.from_matrix(rotation(f.q)).inv()*truth).magnitude(),1e-6)

    def test_timing_wrap_missing_duplicate_backward_and_batch_arrival(self):
        t=LinkTiming();ns=10_000_000
        t.observe(0xfffffffe,ns)
        self.assertEqual(t.observe(0,ns+2_000_000)['missing_samples'],0)
        d=t.observe(6,ns+8_000_000); self.assertEqual(d['missing_samples'],2)
        self.assertEqual(t.observe(6,ns+8_000_000)['clock_duplicates'],1)
        d=t.observe(2,ns+9_000_000);self.assertEqual(d['clock_resets'],1)
        t.observe(4,ns+10_000_000)
        self.assertEqual(t.observe(6,ns+10_000_000)['missing_samples'],2)


if __name__=='__main__':unittest.main()
