"""Protocol and ROS contract regression tests, including captured real packets."""
import binascii
from dataclasses import replace
import json
from pathlib import Path
import struct
import zlib

import numpy as np
import pytest

from mid360_lidar.protocol import (ProtocolError, pack_command, parse_command,
                                   pack_parameters, parse_parameters, parse_data)
from mid360_lidar.driver import Config
from mid360_lidar.wire import Decoder, encode, DATA
from mid360_lidar.points import decode_points, ROS_POINT_DTYPE
from mid360_lidar.ros_support import ClockMapper, cloud_message, imu_messages


def packet(kind=1, points=None, timestamp=2_000_000_000, interval=10000, time_type=0):
    if points is None:
        points = [(1000, -2000, 500, 17, 2), (0, 0, 0, 0, 0), (3000, 0, -1000, 99, 4)]
    formats = {0: "<6f", 1: "<iiiBB", 2: "<hhhBB", 3: "<IHHBB"}
    payload = b"".join(struct.pack(formats[kind], *p) for p in points)
    raw = bytearray(36+len(payload))
    struct.pack_into("<BHHHHBBB", raw, 0, 0, len(raw), interval, len(points), 3, 0, kind, time_type)
    struct.pack_into("<Q", raw, 28, timestamp)
    raw[36:] = payload
    struct.pack_into("<I", raw, 24, zlib.crc32(raw[28:]))
    return bytes(raw)


def test_crc_standard_check_vectors_and_command_layout():
    assert binascii.crc_hqx(b"123456789", 0xFFFF) == 0x29B1
    assert zlib.crc32(b"123456789") == 0xCBF43926
    raw = pack_command(0x0100, 0x12345678, b"123456789")
    assert raw[:12].hex() == "aa0021007856341200010000"
    assert raw[20:24].hex() == "2639f4cb"
    assert parse_command(raw).payload == b"123456789"
    empty = pack_command(0, 7)
    assert len(empty) == 24 and empty[20:24] == b"\0"*4


@pytest.mark.parametrize("index", [0, 1, 2, 4, 8, 18, 20, 24])
def test_corrupt_command_rejected(index):
    raw = bytearray(pack_command(0x0100, 9, b"hello"))
    raw[index] ^= 1
    with pytest.raises(ProtocolError):
        parse_command(bytes(raw))


def test_parameter_lengths_and_duplicate_rejection():
    values = {0x0006: b"12345678", 0x001C: b"\x01"}
    assert parse_parameters(pack_parameters(values)) == values
    with pytest.raises(ProtocolError):
        parse_parameters(pack_parameters(values)[:-1])
    with pytest.raises(ProtocolError):
        parse_parameters(pack_parameters(values)+b"\0")
    with pytest.raises(ProtocolError):
        parse_parameters(b"\x01\0\0", response=True)


@pytest.mark.parametrize("kind,points,expected", [
    (1, [(1000, -2000, 500, 17, 2)], [1., -2., .5]),
    (2, [(100, -200, 50, 17, 2)], [1., -2., .5]),
    (3, [(2000, 9000, 9000, 17, 2)], [0., 2., 0.]),
])
def test_coordinate_units_and_vectorized_decoder(kind, points, expected):
    p = parse_data(packet(kind, points))
    assert np.allclose(next(p.points())[:3], expected)
    xyz, intensity, tag, offset = decode_points(p)
    assert np.allclose(xyz[0], expected, atol=1e-6)
    assert intensity.tolist() == [17] and tag.tolist() == [2]
    assert offset.tolist() == [0]


def test_timestamp_interpolation_uses_last_minus_first():
    p = parse_data(packet(interval=10000))
    assert [v[-1] for v in p.points()] == [2_000_000_000, 2_000_500_000, 2_001_000_000]


def test_imu_units_no_orientation_claim():
    p = parse_data(packet(0, [(1., -2., .5, 0., 0., 1.)], interval=0))
    gyro, accel = next(p.imu())
    assert gyro == (1., -2., .5) and accel == (0., 0., 9.80665)
    msg = next(imu_messages(p, 10_500_000_123, "sensor_imu"))
    assert msg.header.stamp.sec == 10 and msg.header.stamp.nanosec == 500_000_123
    assert msg.orientation_covariance[0] == -1
    assert msg.linear_acceleration.z == 9.80665


def test_pointcloud_contract_preserves_timing_after_filtering():
    a = parse_data(packet())
    b = parse_data(packet(timestamp=2_002_000_000))
    msg = cloud_message([a, b], 100_000_000_001, "mid360_link")
    points = np.frombuffer(bytes(msg.data), dtype=ROS_POINT_DTYPE)
    assert msg.width == 4 and msg.height == 1 and msg.point_step == 40
    assert msg.row_step == len(msg.data) == 160
    assert points["offset_time"].tolist() == [0, 1000000, 2000000, 3000000]
    assert np.allclose(points["time"], [0., .001, .002, .003])
    assert np.allclose(points["timestamp"], [2., 2.001, 2.002, 2.003])
    assert points["tag"].tolist() == [2, 4, 2, 4]
    assert msg.header.stamp.nanosec == 1 and msg.header.frame_id == "mid360_link"


def test_zero_crc_requires_explicit_compatibility_and_nonzero_stays_strict():
    raw = bytearray(packet())
    raw[24:28] = b"\0"*4
    with pytest.raises(ProtocolError):
        parse_data(bytes(raw))
    assert not parse_data(bytes(raw), allow_zero_point_crc=True).crc_verified
    raw[24] = 1
    with pytest.raises(ProtocolError):
        parse_data(bytes(raw), allow_zero_point_crc=True)
    raw = bytearray(packet(0, [(0., 0., 0., 0., 0., 1.)]))
    raw[24:28] = b"\0"*4
    with pytest.raises(ProtocolError):
        parse_data(bytes(raw), allow_zero_point_crc=True)


@pytest.mark.parametrize("change", ["truncate", "count", "version", "time_type", "payload"])
def test_bad_data_rejected(change):
    raw = bytearray(packet())
    if change == "truncate":
        raw = raw[:-1]
    elif change == "count":
        raw[5] += 1
    elif change == "version":
        raw[0] = 1
    elif change == "time_type":
        raw[11] = 7
    else:
        raw[-1] ^= 1
    with pytest.raises(ProtocolError):
        parse_data(bytes(raw))


def test_capture_regression():
    fixtures = json.loads((Path(__file__).parent/"fixtures/mid360_packets.json").read_text())
    point = parse_data(bytes.fromhex(fixtures["point"]), allow_zero_point_crc=True)
    imu = parse_data(bytes.fromhex(fixtures["imu"]))
    assert point.count == 96 and point.data_type == 1 and not point.crc_verified
    assert imu.count == 1 and imu.crc_verified
    assert np.allclose(decode_points(point)[0], np.array(list(point.points()))[:, :3])


def test_binary_framing_split_and_truncated():
    source = encode(DATA, packet(), 123, 456)
    decoder = Decoder()
    out = []
    for b in source*2:
        out.extend(decoder.feed(bytes([b])))
    assert len(out) == 2 and out[0][2:] == (123, 456)
    decoder.finish()
    decoder.feed(source[:-1])
    with pytest.raises(ValueError):
        decoder.finish()
    with pytest.raises(ValueError):
        Decoder().feed(b"bad!"+source[4:])


def test_shared_clock_ordering_reset_and_no_unsynced_epoch():
    mapper = ClockMapper()
    first = parse_data(packet(), 100_000_000_000)
    assert mapper.map(first) == 100_000_000_000
    imu = parse_data(packet(0, [(0., 0., 0., 0., 0., 1.)], timestamp=1_999_000_000), 100_005_000_000)
    assert mapper.map(imu) == 99_999_000_000
    assert mapper.map(replace(first, timestamp_ns=1_999_999_000)) is None
    reset = replace(first, timestamp_ns=5, receive_time_ns=101_000_000_000)
    assert mapper.map(reset) == 101_000_000_000 and mapper.generation == 1
    with pytest.raises(ValueError):
        ClockMapper("sensor").map(first)
    synced = replace(first, timestamp_ns=100_000_000_000, time_type=1)
    assert ClockMapper("sensor").map(synced) == synced.timestamp_ns


def test_config_requires_unicast_and_unique_ports():
    with pytest.raises(ValueError):
        Config("192.168.1.132", "0.0.0.0")
    with pytest.raises(ValueError):
        Config("192.168.1.132", "192.168.1.50", imu_port=56301)
