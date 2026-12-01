"""Independent S600 N300 service: 500 Hz raw data and ESKF, no PC dependency."""
import json
from array import array
import signal
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu, MagneticField, Temperature, FluidPressure
from std_msgs.msg import String, UInt8MultiArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from .driver import Driver
from .stream import DEFAULT_BAUD, DEFAULT_DEVICE
from .ros_support import ClockMapper, imu_message, stamp
from .binary import encode as encode_binary


class N300Node(Node):
    def __init__(self):
        super().__init__("n300_driver")
        defaults = dict(device=DEFAULT_DEVICE, baud=DEFAULT_BAUD, frame_id="n300_link_rfu",
                        preview_hz=50., queue_capacity=2000)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.options = {k: self.get_parameter(k).value for k in defaults}
        if self.get_parameter("use_sim_time").value:
            raise ValueError("Live N300 requires use_sim_time=false")
        if not 1 <= self.options["preview_hz"] <= 100:
            raise ValueError("preview_hz must be in 1..100")
        self.add_on_set_parameters_callback(self.parameters)
        qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.pubs = {name: self.create_publisher(cls, "n300/"+name, qos)
                     for name, cls in (("imu_raw", Imu), ("mag", MagneticField),
                                       ("temperature", Temperature), ("pressure", FluidPressure),
                                       ("raw", String), ("raw_binary", UInt8MultiArray))}
        self.diag = self.create_publisher(DiagnosticArray, "n300/diagnostics", 10)
        self.mapper = ClockMapper()
        self.count = self.stale_drops = 0
        self.last_slow = 0
        self.json_published = self.binary_published = 0
        self.filter_process = None
        self.driver = Driver(self.options["device"], self.options["baud"], self.options["queue_capacity"])
        self.driver.open()
        try:
            # A separate interpreter keeps ESKF linear algebra off the serial /
            # ROS publication GIL. It subscribes, never opens another serial fd.
            command = [sys.executable, "-u", "-m", "n300_imu.filter_node", "--ros-args",
                "-p", "preview_hz:="+str(self.options["preview_hz"]),
                "-r", "__ns:="+self.get_namespace()]
            for topic in ("raw", "raw_binary", "imu", "sample", "filter_diagnostics"):
                command += ["-r", "n300/"+topic+":="+self.resolve_topic_name("n300/"+topic)]
            command += ["-r", "n300/recalibrate:="+self.resolve_service_name("n300/recalibrate")]
            self.filter_process = subprocess.Popen(command)
        except Exception:
            self.driver.close()
            raise
        self.create_timer(.002, self.drain)
        self.create_timer(1., self.diagnostics)

    def parameters(self, params):
        rejected = any(p.name in self.options or (p.name == "use_sim_time" and p.value) for p in params)
        return SetParametersResult(successful=not rejected, reason="Acquisition parameters require restart" if rejected else "")

    def drain(self):
        if self.filter_process.poll() is not None:
            raise RuntimeError("N300 ESKF process exited; restarting sensor service")
        for item in self.driver.poll(timeout=0, limit=100):
            if time.monotonic_ns() - item.receive_monotonic_ns > 250_000_000:
                self.stale_drops += 1
                continue
            s = item.sample
            ns = self.mapper.map(s.device_time_ms, item.receive_time_ns)
            if ns is None:
                continue
            frame = self.options["frame_id"]
            self.pubs["imu_raw"].publish(imu_message(s, ns, frame))
            mag = stamp(MagneticField(), ns, frame)
            mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = (x*1e-6 for x in s.mag_ut)
            self.pubs["mag"].publish(mag)
            # Full HI91 fields at device rate, including vendor attitude as raw
            # reference only. JSON uses no proprietary ROS message dependency.
            binary=UInt8MultiArray(data=array('B',encode_binary(s,ns,item.receive_time_ns,frame)))
            self.pubs['raw_binary'].publish(binary)
            self.binary_published += 1
            # Legacy JSON keeps the same fields and full device rate when used;
            # the filter no longer forces this compatibility path to run.
            if self.pubs['raw'].get_subscription_count():
                raw = s.as_dict()
                raw.update(stamp_ns=ns, frame_id=frame, receive_time_ns=item.receive_time_ns)
                self.pubs["raw"].publish(String(data=json.dumps(raw, separators=(",", ":"), allow_nan=False)))
                self.json_published += 1
            self.count += 1
            if ns - self.last_slow >= 200_000_000:
                temp, pressure = stamp(Temperature(), ns, frame), stamp(FluidPressure(), ns, frame)
                temp.temperature, pressure.fluid_pressure = float(s.temperature_c), float(s.pressure_pa)
                self.pubs["temperature"].publish(temp)
                self.pubs["pressure"].publish(pressure)
                self.last_slow = ns

    def diagnostics(self):
        info = self.driver.status()
        info.update(samples_published=self.count, stale_drops=self.stale_drops,
                    expected_rate_hz=500, timestamp_mode="host_aligned",
                    frame_id=self.options["frame_id"], yaw_reference="startup relative",
                    timestamp_resets=self.mapper.resets, algorithm_location="S600 separate process",
                    filter_pid=self.filter_process.pid, filter_transport='binary-v1',
                    binary_published=self.binary_published, legacy_json_published=self.json_published)
        info["options"] = self.options
        level, message = 0, "500 Hz raw acquisition active; ESKF runs in separate process"
        if info["queue_drops"] or self.stale_drops or info["stats"]["crc_errors"]:
            level, message = 1, "Acquisition quality counters nonzero; inspect values"
        if info["age_s"] is None or info["age_s"] > .5 or info["error"]:
            level, message = 2, info["error"] or "N300 data missing/stale"
        # diagnostic_msgs uses `byte`: Jazzy generates bytes constants, while
        # older distro bindings use integers. Use the generated constants.
        levels = (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR)
        status = DiagnosticStatus(level=levels[level], name="n300/acquisition", message=message, hardware_id=self.options["device"])
        status.values = [KeyValue(key=k, value=json.dumps(v, ensure_ascii=False)) for k, v in info.items()]
        out = DiagnosticArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.status = [status]
        self.diag.publish(out)

    def close(self):
        self.driver.close()
        if self.filter_process and self.filter_process.poll() is None:
            self.filter_process.send_signal(signal.SIGINT)
            try:
                self.filter_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.filter_process.kill()
                self.filter_process.wait()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = N300Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
