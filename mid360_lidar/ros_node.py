"""Standalone ROS 2 node. No PC/SSH/Qt dependency; sole owner of lidar sockets."""
import json
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import PointCloud2, Imu
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from .driver import Config, Driver
from .ros_support import ClockMapper, cloud_message, imu_messages


class Mid360Node(Node):
    def __init__(self):
        super().__init__("mid360_driver")
        defaults = dict(lidar_ip="192.168.1.132", host_ip="192.168.1.50",
                        frame_id="mid360_link", imu_frame_id="mid360_imu",
                        publish_hz=10., timestamp_mode="host_aligned", drop_zero_points=True,
                        allow_zero_point_crc=False, configure_lidar=True, queue_capacity=512)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.options = {key: self.get_parameter(key).value for key in defaults}
        if not .5 <= self.options["publish_hz"] <= 50:
            raise ValueError("publish_hz must be in 0.5..50")
        if not 16 <= self.options["queue_capacity"] <= 8192:
            raise ValueError("queue_capacity must be in 16..8192")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("Live MID360 acquisition requires use_sim_time=false")
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.points_pub = self.create_publisher(PointCloud2, "mid360/points", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "mid360/imu", qos_profile_sensor_data)
        self.diag_pub = self.create_publisher(DiagnosticArray, "mid360/diagnostics", 10)
        self.mapper = ClockMapper(self.options["timestamp_mode"])
        self.driver = Driver(Config(self.options["lidar_ip"], self.options["host_ip"],
                                    allow_zero_point_crc=self.options["allow_zero_point_crc"]))
        self.pending = queue.Queue(maxsize=self.options["queue_capacity"])
        self.stop_event = threading.Event()
        self.state_lock = threading.Lock()
        self.latest_status = {}
        self.error = ""
        self.queue_drops = 0
        self.stale_drops = 0
        self.time_drops = 0
        self.clouds_published = self.imu_published = 0
        self.cloud = []
        self.cloud_stamp = 0
        self.cloud_generation = 0
        self.started = time.monotonic()
        self.thread = threading.Thread(target=self.acquire, daemon=True)
        self.thread.start()
        self.create_timer(.005, self.drain)
        self.create_timer(1., self.diagnostics)

    def _validate_parameters(self, params):
        if any(p.name in self.options or (p.name == "use_sim_time" and p.value) for p in params):
            return SetParametersResult(successful=False, reason="Acquisition parameters require node restart")
        return SetParametersResult(successful=True)

    def acquire(self):
        last_status = 0.
        try:
            self.driver.open()
            if self.options["configure_lidar"]:
                self.driver.configure()
            while not self.stop_event.is_set():
                for kind, packet in self.driver.poll(.02):
                    if kind in ("point", "imu"):
                        try:
                            self.pending.put_nowait(packet)
                        except queue.Full:
                            self.queue_drops += 1
                if time.monotonic()-last_status > .2:
                    with self.state_lock:
                        self.latest_status = self.driver.status()
                    last_status = time.monotonic()
        except Exception as exc:
            self.error = str(exc)
        finally:
            self.driver.close()
            with self.state_lock:
                self.latest_status = self.driver.status()

    def publish_cloud(self):
        if not self.cloud:
            return
        msg = cloud_message(self.cloud, self.cloud_stamp, self.options["frame_id"], self.options["drop_zero_points"])
        if msg.width:
            self.points_pub.publish(msg)
            self.clouds_published += 1
        self.cloud.clear()

    def drain(self):
        if self.error or not self.thread.is_alive():
            raise RuntimeError(self.error or "MID360 acquisition stopped")
        with self.state_lock:
            age = self.latest_status.get("point_age_s")
        if time.monotonic() - self.started > 8 and (age is None or age > 5):
            raise RuntimeError("MID360 point stream missing for 5 seconds; restart required")
        for _ in range(512):
            try:
                packet = self.pending.get_nowait()
            except queue.Empty:
                break
            if time.monotonic_ns()-packet.receive_monotonic_ns > 500_000_000:
                self.stale_drops += 1
                self.cloud.clear()
                continue
            try:
                stamp_ns = self.mapper.map(packet)
                if stamp_ns is None:
                    self.time_drops += 1
                    continue
                if self.cloud_generation != self.mapper.generation:
                    self.cloud.clear()
                    self.cloud_generation = self.mapper.generation
                if packet.data_type == 0:
                    for msg in imu_messages(packet, stamp_ns, self.options["imu_frame_id"]):
                        self.imu_pub.publish(msg)
                        self.imu_published += 1
                    continue
                if self.cloud and packet.timestamp_ns-self.cloud[0].timestamp_ns >= int(1e9/self.options["publish_hz"]):
                    # Don't publish old partial frames after an input outage.
                    if packet.receive_monotonic_ns-self.cloud[-1].receive_monotonic_ns > 500_000_000:
                        self.cloud.clear()
                    else:
                        self.publish_cloud()
                if not self.cloud:
                    self.cloud_stamp = stamp_ns
                self.cloud.append(packet)
            except Exception as exc:
                self.error = str(exc)
                self.stop_event.set()
                self.cloud.clear()
                break
        if self.cloud and time.monotonic_ns()-self.cloud[-1].receive_monotonic_ns > 500_000_000:
            self.cloud.clear()

    def diagnostics(self):
        with self.state_lock:
            info = dict(self.latest_status)
        info.update(queue_drops=self.queue_drops, stale_drops=self.stale_drops,
                    time_drops=self.time_drops, queue_depth=self.pending.qsize(),
                    clouds_published=self.clouds_published, imu_published=self.imu_published,
                    timestamp_mode=self.mapper.mode, clock_generation=self.mapper.generation,
                    clock_offset_ns=self.mapper.offset, error=self.error)
        info["options"] = self.options
        age = info.get("point_age_s")
        imu_age = info.get("imu_age_s")
        level, message = DiagnosticStatus.OK, "Receiving point cloud and IMU"
        if info.get("point_packets_without_crc"):
            level, message = DiagnosticStatus.WARN, "Point CRC absent in firmware; compatibility enabled"
        if any(info.get(k, 0) for k in ("invalid_packets", "socket_drops", "queue_drops", "stale_drops", "time_drops")):
            level, message = DiagnosticStatus.WARN, "Data quality counters are nonzero; inspect values"
        if age is None or age > .6 or imu_age is None or imu_age > .6:
            level, message = DiagnosticStatus.ERROR, "Point cloud or IMU missing/stale"
        if self.error or not self.thread.is_alive():
            level, message = DiagnosticStatus.ERROR, self.error or "Acquisition stopped"
        status = DiagnosticStatus(level=level, name="mid360/acquisition", message=message,
                                  hardware_id=self.options["lidar_ip"])
        status.values = [KeyValue(key=k, value=json.dumps(v, ensure_ascii=False)) for k, v in info.items()]
        out = DiagnosticArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.status = [status]
        self.diag_pub.publish(out)

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=8.)
        if self.thread.is_alive():
            self.get_logger().error("Acquisition shutdown timed out")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Mid360Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Jazzy can raise RCLError if SIGINT invalidates the context while
        # constructing a wait set. Suppress only after actual ROS shutdown.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
