"""Gravity must not observe heading, while tilt/bias tracking still works."""

import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from n300_imu.eskf import AttitudeESKF, rotation, rpy_degrees
from n300_imu.protocol import GRAVITY


def scipy_quaternion(r):
    q=r.as_quat();return np.r_[q[3],q[:3]]


class GravityYawTests(unittest.TestCase):
    def test_reinitialization_clears_old_update_diagnostics(self):
        f=AttitudeESKF();f.initialize([0,0,GRAVITY],[0,0,0])
        f.correct_acc([.1,0,GRAVITY]);self.assertTrue(f.acc_used)
        self.assertGreater(np.linalg.norm(f.last_acc_correction),0.)
        f.initialize([0,0,GRAVITY],[0,0,0])
        self.assertFalse(f.acc_used);self.assertIsNone(f.last_nis)
        np.testing.assert_array_equal(f.last_acc_correction,np.zeros(6))

    def test_correlated_covariance_cannot_inject_gravity_axis_angle_or_bias(self):
        for pitch in (-40.,0.,89.9,90.):
            with self.subTest(pitch=pitch):
                attitude=Rotation.from_euler('ZXY',[62,pitch,17],degrees=True)
                h=attitude.inv().apply([0.,0.,1.])
                t1=np.cross(h,np.eye(3)[np.argmin(abs(h))]);t1/=np.linalg.norm(t1)
                B=np.column_stack([t1,np.cross(h,t1),h])
                f=AttitudeESKF();f.initialize(h*GRAVITY,[0,0,0]);f.q=scipy_quaternion(attitude)
                # Large, valid correlations from observable tilt to unobserved
                # heading/bias make an unconstrained Kalman gain fail this test.
                L=np.diag([.05,.05,.5,.003,.003,.006]);L[2,0]=.4;L[5,1]=.008
                T=np.zeros((6,6));T[:3,:3]=T[3:,3:]=B;f.P=T@L@L.T@T.T
                prior=f.P.copy();q0=Rotation.from_matrix(rotation(f.q));b0=f.bias.copy()
                true=q0*Rotation.from_rotvec(.02*B[:,0]+.01*B[:,1])
                acc=true.inv().apply([0,0,GRAVITY]);f.correct_acc(acc)
                self.assertTrue(f.acc_used)
                delta=(q0.inv()*Rotation.from_matrix(rotation(f.q))).as_rotvec()
                self.assertLess(abs(h@delta),1e-12)
                self.assertLess(abs(h@(f.bias-b0)),1e-12)
                err0=np.linalg.norm(q0.inv().apply([0,0,GRAVITY])-acc)
                err1=np.linalg.norm(rotation(f.q).T@np.array([0,0,GRAVITY])-acc)
                # With P_tilt=.05² and R=.025², nominal gain is 0.8.
                self.assertLess(err1,err0*.25)
                self.assertGreater(np.linalg.eigvalsh(f.P).min(),-1e-12)
                np.testing.assert_allclose(f.P,f.P.T,atol=1e-13)
                # Independently differentiate the error-chart reset with SciPy,
                # then check Joseph preserved each unobservable marginal before
                # that coordinate change. Merely changing q/display would fail.
                eps=1e-7
                J=np.column_stack([(Rotation.from_rotvec(-delta)*Rotation.from_rotvec(delta+eps*np.eye(3)[i])).as_rotvec()/eps for i in range(3)])
                reset=np.eye(6);reset[:3,:3]=J
                undo=np.linalg.inv(reset);posterior=undo@f.P@undo.T
                for n in (np.r_[h,[0,0,0]],np.r_[[0,0,0],h]):
                    self.assertAlmostEqual(float(n@posterior@n),float(n@prior@n),delta=1e-8)

    def test_tilted_static_noise_does_not_create_heading_drift(self):
        rng=np.random.default_rng(3851)
        true=Rotation.from_euler('ZXY',[0,32,-24],degrees=True)
        h=true.inv().apply([0,0,1]);f=AttitudeESKF();f.initialize(h*GRAVITY,[0,0,0])
        initial_q=f.q.copy()
        for _ in range(5000):
            f.predict(rng.normal(0,np.radians([.13,.32,.13])),.002)
            f.correct_acc(h*GRAVITY+rng.normal(0,.015,3))
        error=(true.inv()*Rotation.from_matrix(rotation(f.q))).magnitude()
        self.assertLess(np.degrees(error),.15)
        self.assertLess(abs(rpy_degrees(f.q)[2]-rpy_degrees(initial_q)[2]),.15)
        up=rotation(f.q).T@np.array([0,0,1])
        self.assertGreater(up@f.P[:3,:3]@up,np.radians(29)**2)

    def test_real_yaw_rotation_at_tilt_is_not_frozen(self):
        initial=Rotation.from_euler('ZXY',[0,20,-25],degrees=True)
        h=initial.inv().apply([0,0,1]);f=AttitudeESKF();f.initialize(h*GRAVITY,[0,0,0])
        measured_yaw=[rpy_degrees(f.q)[2]]
        for _ in range(2000):
            f.predict(h*np.radians(90.),.002);f.correct_acc(h*GRAVITY)
            measured_yaw.append(rpy_degrees(f.q)[2])
        unwrapped=np.degrees(np.unwrap(np.radians(measured_yaw)))
        self.assertAlmostEqual(unwrapped[-1]-unwrapped[0],360.,places=6)
        self.assertLess((initial.inv()*Rotation.from_matrix(rotation(f.q))).magnitude(),1e-8)

    def test_observable_tilted_bias_converges_vertical_bias_does_not(self):
        true=Rotation.from_euler('ZXY',[0,-25,30],degrees=True)
        h=true.inv().apply([0.,0.,1.]);t1=np.cross(h,[1.,0.,0.]);t1/=np.linalg.norm(t1)
        t2=np.cross(h,t1);B=np.column_stack([t1,t2,h])
        bias=B@np.radians([.12,-.16,.2])
        f=AttitudeESKF();f.initialize(h*GRAVITY,[0,0,0])
        for _ in range(6000):f.predict(bias,.01);f.correct_acc(h*GRAVITY)
        estimated=np.degrees(B.T@f.bias)
        np.testing.assert_allclose(estimated[:2],[.12,-.16],atol=.015)
        self.assertLess(abs(estimated[2]),.005)


if __name__=='__main__':unittest.main()
