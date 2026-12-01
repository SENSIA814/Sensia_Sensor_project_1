"""Start the standalone S600 ROS node and validate actual subscribed messages."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from diagnostic_msgs.msg import DiagnosticArray

from mid360_lidar.points import ROS_POINT_DTYPE


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=20.)
    parser.add_argument("--output", default="verification/ros_live.json")
    parser.add_argument("--launch", action="store_true", help="Validate the colcon-installed ros2 launch entry")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    output = root/args.output
    output.parent.mkdir(parents=True, exist_ok=True)
    log = output.with_suffix(".log").open("w")
    command = (["ros2", "launch", "mid360_lidar", "mid360.launch.py"] if args.launch
               else [str(root/"mid360_lidar/run_ros2.sh")])
    process = subprocess.Popen(command, cwd=root,
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("mid360_contract_verifier")
    point_times, imu_times, widths, diagnostics, errors = [], [], [], [], []
    first_points = None
    first_imu = None
    exclusive = False

    def cloud(msg):
        nonlocal first_points
        try:
            assert msg.header.frame_id == "mid360_link", ("frame", msg.header.frame_id)
            assert msg.height == 1 and msg.point_step == 40 and not msg.is_bigendian, ("layout", msg.height, msg.point_step, msg.is_bigendian)
            assert msg.row_step == len(msg.data) == msg.width*40, ("size", msg.row_step, len(msg.data), msg.width)
            assert {f.name: f.offset for f in msg.fields} == {name: ROS_POINT_DTYPE.fields[name][1] for name in ROS_POINT_DTYPE.names}, ("fields", [(f.name, f.offset) for f in msg.fields])
            a = np.frombuffer(bytes(msg.data), dtype=ROS_POINT_DTYPE)
            assert len(a) > 100, ("count", len(a))
            assert all(np.isfinite(a[k]).all() for k in ("x", "y", "z", "intensity", "timestamp", "time")), "nonfinite"
            assert np.all(np.diff(a["offset_time"].astype(np.int64)) >= 0), ("offset order", np.diff(a["offset_time"].astype(np.int64)).min())
            assert np.max(a["time"]) < .12, ("time max", a["time"].max())
            assert np.allclose(a["time"], a["offset_time"]*1e-9), "time/offset mismatch"
            ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            assert not point_times or ns > point_times[-1], "nonmonotonic header"
            point_times.append(ns)
            widths.append(msg.width)
            if first_points is None:
                first_points = dict(frame=msg.header.frame_id, fields=[f.name for f in msg.fields],
                                    point_step=msg.point_step, width=msg.width,
                                    first_point={k: a[k][0].item() for k in a.dtype.names},
                                    stamp_ns=ns)
        except Exception as exc:
            errors.append("PointCloud2: "+repr(exc))

    def imu(msg):
        nonlocal first_imu
        try:
            assert msg.header.frame_id == "mid360_imu" and msg.orientation_covariance[0] == -1.
            values = [getattr(msg.angular_velocity, k) for k in ("x", "y", "z")]+[
                getattr(msg.linear_acceleration, k) for k in ("x", "y", "z")]
            assert np.isfinite(values).all()
            ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            assert not imu_times or ns > imu_times[-1]
            imu_times.append(ns)
            if first_imu is None:
                first_imu = dict(frame=msg.header.frame_id, stamp_ns=ns, gyro_rad_s=values[:3], accel_m_s2=values[3:],
                                 orientation_covariance=list(msg.orientation_covariance))
        except Exception as exc:
            errors.append("Imu: "+repr(exc))

    def diag(msg):
        diagnostics.extend(dict(level=int.from_bytes(s.level, "little") if isinstance(s.level, bytes) else int(s.level), message=s.message,
                                values={v.key: json.loads(v.value) for v in s.values}) for s in msg.status)

    subscriptions = [node.create_subscription(PointCloud2, "/mid360/points", cloud, qos_profile_sensor_data),
                     node.create_subscription(Imu, "/mid360/imu", imu, qos_profile_sensor_data),
                     node.create_subscription(DiagnosticArray, "/mid360/diagnostics", diag, 10)]
    start = time.monotonic()
    result = {}
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=.05)
            if process.poll() is not None:
                raise RuntimeError("Driver exited: "+output.with_suffix(".log").read_text())
            if len(point_times) > 5 and not exclusive:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                    try:
                        sock.bind(("192.168.1.50", 56301))
                    except OSError as exc:
                        import errno
                        assert exc.errno == errno.EADDRINUSE
                        exclusive = True
                    else:
                        raise AssertionError("Driver did not hold an exclusive point socket")
        assert len(point_times) > args.duration*7, "Too few point clouds"
        assert len(imu_times) > args.duration*150, "Too few IMU samples"
        assert diagnostics and diagnostics[-1]["level"] == 1, "Expected explicit zero-CRC warning"
        status = diagnostics[-1]["values"]
        assert all(status[k] == 0 for k in ("invalid_packets", "socket_drops", "queue_drops", "stale_drops", "time_drops"))
        assert not errors, errors[:5]
        result = dict(passed=True, duration_s=time.monotonic()-start,
                      point_messages=len(point_times), imu_messages=len(imu_times),
                      cloud_hz=(len(point_times)-1)*1e9/(point_times[-1]-point_times[0]),
                      imu_hz=(len(imu_times)-1)*1e9/(imu_times[-1]-imu_times[0]),
                      point_width_min=min(widths), point_width_max=max(widths),
                      cloud_max_gap_ms=max(np.diff(point_times)).item()/1e6,
                      imu_max_gap_ms=max(np.diff(imu_times)).item()/1e6,
                      first_cloud=first_points, first_imu=first_imu,
                      exclusive_socket=exclusive, last_diagnostic=diagnostics[-1], errors=errors)
    except Exception as exc:
        result = dict(passed=False, error=repr(exc), point_messages=len(point_times), imu_messages=len(imu_times),
                      errors=errors, diagnostics=diagnostics[-2:])
    finally:
        os.killpg(process.pid, signal.SIGINT) if process.poll() is None else None
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
        result["driver_exit_code"] = process.returncode
        log.close()
        node.destroy_node()
        rclpy.shutdown()
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k not in ("last_diagnostic", "first_cloud", "first_imu", "diagnostics")}, indent=2))
    return 0 if result.get("passed") and process.returncode == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
