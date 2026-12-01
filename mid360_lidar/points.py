"""Vectorized decoding for the PC viewer and optional ROS adapter (NumPy)."""
import numpy as np

DTYPES = {
    1: np.dtype([("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("intensity", "u1"), ("tag", "u1")]),
    2: np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("intensity", "u1"), ("tag", "u1")]),
    3: np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"), ("intensity", "u1"), ("tag", "u1")]),
}
# time / offset_time are seconds / ns relative to the first point in the cloud.
# timestamp is device time in seconds, FLOAT64 (not a claim of UTC/PTP lock).
ROS_POINT_DTYPE = np.dtype({
    "names": ["x", "y", "z", "intensity", "tag", "offset_time", "time", "timestamp"],
    "formats": ["<f4", "<f4", "<f4", "<f4", "u1", "<u4", "<f4", "<f8"],
    "offsets": [0, 4, 8, 12, 16, 20, 24, 32], "itemsize": 40})


def decode_points(packet):
    a = np.frombuffer(packet.raw, DTYPES[packet.data_type], offset=36, count=packet.count)
    xyz = np.empty((packet.count, 3), dtype=np.float32)
    if packet.data_type == 3:
        r, theta, phi = a["depth"]*.001, np.deg2rad(a["theta"]*.01), np.deg2rad(a["phi"]*.01)
        xyz[:, 0] = r*np.sin(theta)*np.cos(phi)
        xyz[:, 1] = r*np.sin(theta)*np.sin(phi)
        xyz[:, 2] = r*np.cos(theta)
    else:
        scale = .01 if packet.data_type == 2 else .001
        for i, name in enumerate(("x", "y", "z")):
            xyz[:, i] = a[name]*scale
    offset_ns = np.arange(packet.count, dtype=np.uint64)*packet.interval_ns//max(1, packet.count-1)
    return xyz, a["intensity"], a["tag"], offset_ns
