"""Frozen v1.2 trajectory parity for scalar hot-path optimizations."""
import math
from pathlib import Path
import types
import numpy as np
from n300_imu.eskf import AttitudeESKF, exp_quat, cross3, rpy_degrees


def reference():
    module = types.ModuleType("n300_imu.frozen_performance_reference")
    module.__package__ = "n300_imu"
    path = Path(__file__).parent/"fixtures/n300_eskf_before_performance.py"
    exec(compile(path.read_text(), str(path), "exec"), module.__dict__)
    return module


def test_scalar_helpers_match_numpy_reference():
    old = reference()
    rng = np.random.default_rng(187)
    vectors = [np.zeros(3), np.array([1e-16,0,0]), np.array([math.pi,0,0]), *rng.normal(size=(500,3))]
    for vector in vectors:
        np.testing.assert_allclose(exp_quat(vector),old.exp_quat(vector),atol=3e-16,rtol=3e-15)
        np.testing.assert_allclose(cross3(vector,[.1,-.3,.8]),np.cross(vector,[.1,-.3,.8]),atol=0,rtol=0)


def test_dynamic_eskf_state_and_covariance_unchanged():
    old = reference().AttitudeESKF()
    new = AttitudeESKF()
    for f in (old,new):
        f.initialize([.3,-.4,9.79],[.001,-.002,.0001])
    rng = np.random.default_rng(20261130)
    for i in range(3000):
        gyro = np.array([.08*np.sin(i*.01),.06*np.cos(i*.008),.03])+rng.normal(0,.001,3)
        acc = np.array([.3,-.4,9.79])+rng.normal(0,.02,3)
        if i % 400 < 30:
            acc[0] += 7.  # Exercise gravity rejection as well as normal updates.
        for f in (old,new):
            f.predict(gyro,.002)
            f.correct_acc(acc)
        assert old.acc_used == new.acc_used
    np.testing.assert_allclose(new.q,old.q,atol=1e-12,rtol=1e-12)
    np.testing.assert_allclose(new.bias,old.bias,atol=1e-12,rtol=1e-12)
    np.testing.assert_allclose(new.P,old.P,atol=1e-12,rtol=1e-12)
    np.testing.assert_allclose(rpy_degrees(new.q),rpy_degrees(old.q),atol=1e-10,rtol=1e-10)
