"""Contracts that prevent double ownership, wrong units and lost lidar axes."""
from dataclasses import replace
import os
import pty
import struct
import time
from types import SimpleNamespace
import numpy as np
import pytest
from n300_imu.driver import Driver
from n300_imu.protocol import Parser, GRAVITY
from n300_imu.ros_support import ClockMapper, imu_message
from s600_sensors.cloud import point_records, preview_points
from s600_sensors.control import command

KNOWN = bytes.fromhex("5AA54C0014BB9108152309A2C44708151C00CCE861BE9A35563E65EA723F31D07CBD75DDC5BB6BD724BC8988FC4001006A41AB2A70C296D45041ED03434141F4F4C2CCCAF8BE736A19BEF0001C3D8D375C3F")


def test_clock_wrap_duplicate_and_reanchor():
    clock = ClockMapper()
    base = 1_000_000_000_000
    assert clock.map(0xfffffffe, base) == base
    assert clock.map(0, base+20_000_000) == base+2_000_000
    assert clock.map(0, base+30_000_000) is None
    assert clock.map(2, base+40_000_000) == base+4_000_000
    assert clock.map(2000, base+2_000_000_000) == base+2_000_000_000
    assert clock.resets == clock.duplicates == 1


def test_ros_imu_units_unknown_attitude_and_explicit_frame():
    sample = replace(Parser().feed(KNOWN)[0], acc_g=(0., 0., 1.), gyro_deg_s=(180., 0., -90.))
    raw = imu_message(sample, 12_000_000_007, "n300_link_rfu")
    assert raw.orientation_covariance[0] == -1
    assert raw.angular_velocity.x == pytest.approx(np.pi)
    assert raw.linear_acceleration.z == GRAVITY
    assert raw.header.frame_id == "n300_link_rfu" and raw.header.stamp.nanosec == 7
    fused = imu_message(sample, 12, "rfu", dict(ready=True, quat_wxyz=[1., 0., 0., 0.]))
    assert fused.orientation.w == 1 and fused.orientation_covariance[0] == 0
    assert fused.linear_acceleration.z == GRAVITY  # not falsely labeled free acceleration


def test_serial_thread_full_frames_and_ownership():
    master, slave = pty.openpty()
    path = os.ttyname(slave)
    driver = Driver(path, capacity=16)
    try:
        driver.open()
        with pytest.raises(OSError):
            Driver(path).open()
        os.write(master, KNOWN[:17])
        os.write(master, KNOWN[17:]+KNOWN*30)
        deadline = time.monotonic()+2
        while driver.parser.stats["samples"] < 31 and time.monotonic() < deadline:
            time.sleep(.005)
        rows = driver.poll(0, 100)
        assert len(rows) == 16 and driver.queue_drops == 15
        assert all(r.sample.device_time_ms == 1840392 for r in rows)
        assert rows[-1].receive_time_ns > 0 and rows[-1].receive_monotonic_ns > 0
        assert driver.status()["device_commands_sent"] == 0
    finally:
        driver.close()
        os.close(master)
        os.close(slave)
    assert not driver.thread.is_alive()


@pytest.mark.parametrize("big", [False, True])
def test_lidar_negative_z_and_padded_rows(big):
    endian = ">" if big else "<"
    fields = [SimpleNamespace(name=k, datatype=7, count=1, offset=i*4)
              for i,k in enumerate(("x", "y", "z", "intensity"))]
    data = struct.pack(endian+"4f", 1., 2., -3., 20.)+b"padding!"+struct.pack(endian+"4f", -1., 0., 0., 40.)+b"padding!"
    msg = SimpleNamespace(is_bigendian=big, fields=fields, point_step=16, row_step=24, width=1, height=2, data=data)
    records = point_records(msg)
    assert records["z"].tolist() == [-3., 0.]
    assert preview_points(msg).shape == (2, 4)
    assert preview_points(msg, 1)[0, 2] == -3
    msg.data = data[:-1]
    with pytest.raises(ValueError):
        point_records(msg)


@pytest.mark.parametrize("sensor,action", [("n300; reboot", "restart"), ("mid360", "stop; reboot"), ("head_d457", "stop")])
def test_service_control_isolation(sensor, action):
    with pytest.raises(ValueError):
        command(sensor, action)


def test_unit_target_exact():
    assert command("n300", "restart") == ["sudo", "-n", "systemctl", "restart", "n300-imu.service"]
    assert command("mid360", "stop")[-1] == "mid360-lidar.service"


def test_preview_cloud_lossless_and_legacy_wire():
    from s600_sensors.cloud_wire import encode_cloud, decode_cloud
    values = np.tile(np.array([[1., -2., -3.5, 255.], [-.001, 0., 4., 0.]], dtype='<f4'), (9000, 1))
    raw = values.tobytes()
    codec, payload = encode_cloud(raw)
    assert codec == 'f32-zlib' and len(payload) < len(raw)
    assert decode_cloud(dict(count=len(values), codec=codec), payload) == raw
    assert decode_cloud(dict(count=len(values)), raw) == raw


def test_preview_cloud_rejects_corruption_and_oversized_expansion():
    import zlib
    from s600_sensors.cloud_wire import decode_cloud
    for metadata, payload in [
        (dict(count=1, codec='f32-zlib'), zlib.compress(bytes(17))),
        (dict(count=1, codec='f32-zlib'), zlib.compress(bytes(16))[:-1]),
        (dict(count=1), bytes(15)),
        (dict(count=100001), b''),
        (dict(count=True), bytes(16)),
        (dict(count=1, codec='unknown'), bytes(16)),
    ]:
        with pytest.raises(ValueError): decode_cloud(metadata, payload)


def test_sensor_receive_notifications_coalesce_without_losing_wakeup():
    # Isolated Qt core loop: no display, SSH or ROS services are opened.
    import subprocess
    import sys
    source = '''
import threading,time
from PyQt5 import QtCore
from s600_sensors.panel import Worker
app=QtCore.QCoreApplication([])
worker=Worker('unused','unused');received=[]
class Sink(QtCore.QObject):
    @QtCore.pyqtSlot()
    def consume(self):
        value=worker.take()
        if value: received.append(value[0]['sequence'])
sink=Sink();worker.data_ready.connect(sink.consume,QtCore.Qt.QueuedConnection)
def burst(start):
    for index in range(start,start+100):
        worker.receive(dict(board_monotonic=time.monotonic(),sequence=index),b'')
for start in (0,100):
    thread=threading.Thread(target=burst,args=(start,));thread.start();thread.join()
    app.processEvents()
assert received==[99,199], received
assert worker.take() is None
'''
    subprocess.run([sys.executable, '-c', source], check=True, timeout=15)


@pytest.mark.parametrize("value", [1, b"\x01", "\x01"])
def test_diagnostic_level_cross_ros_distros(value):
    from s600_sensors.messages import diagnostic_level
    assert diagnostic_level(value) == 1


def test_saved_parameter_isolation_and_validation(tmp_path):
    from s600_sensors.configuration import save, validate
    root = tmp_path / "sensor_config"
    root.mkdir()
    (root/"mid360.yaml").write_text("mid360_driver:\n  ros__parameters:\n    publish_hz: 10.0\n    lidar_ip: 192.168.1.132\n")
    original = "n300_driver:\n  ros__parameters:\n    preview_hz: 50.0\n"
    (root/"n300.yaml").write_text(original)
    save("mid360", {"publish_hz": 12.5}, tmp_path)
    assert (root/"n300.yaml").read_text() == original
    assert "192.168.1.132" in (root/"mid360.yaml").read_text()
    assert list(root.glob("mid360.yaml.*.bak"))
    for changes in ({"publish_hz":float("nan")}, {"publish_hz":True}, {"lidar_ip":"1.2.3.4"}, {"drop_zero_points":"false"}):
        with pytest.raises(ValueError):
            validate("mid360", changes)
