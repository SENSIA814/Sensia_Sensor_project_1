import numpy as np
import pytest
from oak_camera.capture import ImuJoin, Optics, Projector, requested_rates


def test_independent_rgb_and_stereo_rate_defaults_and_legacy_config():
    assert requested_rates({}) == (60., 30.)
    assert requested_rates({"fps": 15}) == (15., 15.)
    assert requested_rates({"fps": 30, "rgb_fps": 60}) == (60., 30.)
    for config in ({"fps": 60}, {"rgb_fps": 61}, {"rgb_fps": True}, {"fps": float("nan")}):
        with pytest.raises(ValueError):
            requested_rates(config)


def test_right_optical_cloud_preserves_units_axes_and_invalid_depth():
    k = np.array([[100., 0., 1.], [0., 100., 0.], [0., 0., 1.]])
    optics = Optics("right_optical", (3, 2), k, np.zeros(5))
    depth_mm = np.array([[0, 1000, 2000], [1000, 0, 0]], dtype=np.uint16)
    points = Projector(optics).xyz(depth_mm)
    np.testing.assert_allclose(points, [(0, 0, 1), (.02, 0, 2), (-.01, .01, 1)])
    assert points.dtype == np.float32


def test_combined_imu_only_uses_bracketing_acceleration_at_gyro_time():
    imu = ImuJoin()
    imu.accel.extend([(0, (0., 0., 0.)), (10_000_000, (2., 4., 6.))])
    imu.gyro.extend([(5_000_000, (1., 0., 0.)), (16_000_000, (2., 0., 0.))])
    assert list(imu.joined()) == [(5_000_000, (1., 0., 0.), (1., 2., 3.))]
    imu.accel.append((60_000_000, (10., 10., 10.)))
    assert list(imu.joined()) == []
