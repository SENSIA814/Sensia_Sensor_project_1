"""Independent NumPy reference parity, including covariance and rejected updates."""
from pathlib import Path
import numpy as np
import pytest
from n300_imu.eskf import AttitudeESKF
from n300_imu.native_eskf import NativeAttitudeESKF,make_filter


@pytest.mark.skipif(not (Path(__file__).parents[1]/'n300_imu/native/build/libn300_eskf.so').exists(),reason='Build native kernel to test parity')
def test_native_matches_numpy_trajectory_and_uncertainty():
    reference,native=AttitudeESKF(),NativeAttitudeESKF()
    for f in (reference,native):f.initialize([.3,-.4,9.79],[.001,-.002,.0001])
    rng=np.random.default_rng(20261201)
    for i in range(3000):
        gyro=np.array([.08*np.sin(i*.01),.06*np.cos(i*.008),.03])+rng.normal(0,.001,3)
        acc=np.array([.3,-.4,9.79])+rng.normal(0,.02,3)
        if i%400<30:acc[0]+=7
        dt=.002 if i%501 else .05
        for f in (reference,native):f.predict(gyro,dt);f.correct_acc(acc)
        assert reference.acc_used==native.acc_used
        np.testing.assert_allclose(native.q,reference.q,atol=2e-11,rtol=2e-11)
        np.testing.assert_allclose(native.bias,reference.bias,atol=2e-11,rtol=2e-11)
        np.testing.assert_allclose(native.P,reference.P,atol=2e-11,rtol=2e-11)
        np.testing.assert_allclose(native.last_acc_correction,reference.last_acc_correction,atol=2e-11,rtol=2e-11)
    assert native.backend=='eigen-fp64' and not native.backend_error
    assert np.linalg.eigvalsh(native.P).min()>0
    assert abs(native.last_gravity_angle_component)<1e-12
    assert abs(native.last_gravity_bias_component)<1e-12


def test_explicit_numpy_backend_is_available(monkeypatch):
    monkeypatch.setenv('N300_ESKF_BACKEND','numpy')
    assert type(make_filter()) is AttitudeESKF
    monkeypatch.setenv('N300_ESKF_BACKEND','unknown')
    with pytest.raises(ValueError):make_filter()


def test_missing_native_kernel_falls_back_but_explicit_native_reports_error(monkeypatch):
    from n300_imu import native_eskf
    def missing(*_):raise OSError('library missing')
    monkeypatch.setattr(native_eskf.ctypes,'CDLL',missing)
    monkeypatch.setenv('N300_ESKF_BACKEND','auto')
    fallback=make_filter()
    assert type(fallback) is AttitudeESKF and fallback.backend_error=='library missing'
    monkeypatch.setenv('N300_ESKF_BACKEND','native')
    with pytest.raises(OSError):make_filter()
