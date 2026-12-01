"""500 Hz ESKF consumer process; serial acquisition has an independent GIL."""
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Imu
from std_msgs.msg import String, UInt8MultiArray
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from .eskf import Estimator, ESKF_REVISION
from .protocol import Sample
from .ros_support import imu_message
from .binary import decode as decode_binary


class FilterNode(Node):
    def __init__(self):
        super().__init__("n300_eskf")
        self.declare_parameter("preview_hz", 50., ParameterDescriptor(read_only=True))
        self.declare_parameter('input_transport','binary',ParameterDescriptor(read_only=True))
        self.input_transport=self.get_parameter('input_transport').value
        if self.input_transport not in ('binary','json'): raise ValueError('input_transport must be binary or json')
        self.preview_hz = self.get_parameter("preview_hz").value
        if not 1 <= self.preview_hz <= 100:
            raise ValueError("preview_hz must be in 1..100")
        self.estimator = Estimator()
        self.last_sample = time.monotonic()
        self.started = self.last_sample
        self.last_preview = 0
        self.received = self.published = self.stale_drops = 0
        self.last_device = None
        self.missing_samples = 0
        self.raw_sub = self.create_subscription(UInt8MultiArray if self.input_transport=='binary' else String,
            'n300/raw_binary' if self.input_transport=='binary' else 'n300/raw', self.receive,
            QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
        self.imu = self.create_publisher(Imu, "n300/imu", QoSProfile(depth=128,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
        self.sample = self.create_publisher(String, "n300/sample", qos_profile_sensor_data)
        self.diag = self.create_publisher(DiagnosticArray, "n300/filter_diagnostics", 10)
        self.reset_service = self.create_service(Trigger, "n300/recalibrate", self.recalibrate)
        self.create_timer(1., self.diagnostics)

    def recalibrate(self, _, response):
        self.estimator = Estimator()
        response.success = True
        response.message = "ESKF reset; keep N300 stationary for at least 2 seconds. Raw acquisition continues."
        return response

    def receive(self, msg):
        if self.input_transport=='binary':
            sample,ns,receive_ns,frame=decode_binary(msg.data)
        else:
            raw=json.loads(msg.data)
            sample=Sample(**{key:raw[key] for key in Sample.__dataclass_fields__})
            ns,receive_ns,frame=raw['stamp_ns'],raw['receive_time_ns'],raw['frame_id']
        self.last_sample = time.monotonic()
        self.received += 1
        if time.time_ns() - receive_ns > 500_000_000:
            self.stale_drops += 1
            return
        if self.last_device is not None:
            delta = (sample.device_time_ms-self.last_device) & 0xffffffff
            if 0 < delta <= 100:
                self.missing_samples += max(0, delta//2-1)
        self.last_device = sample.device_time_ms
        preview_due=ns-self.last_preview >= int(1e9/self.preview_hz)
        estimate = self.estimator.update(sample,detailed=preview_due)
        self.imu.publish(imu_message(sample, ns, frame, estimate))
        self.published += 1
        if estimate and preview_due:
            preview = dict(estimate, stamp_ns=ns, frame_id=frame, samples_published=self.published)
            self.sample.publish(String(data=json.dumps(preview, separators=(",", ":"), allow_nan=False)))
            self.last_preview = ns

    def diagnostics(self):
        age = time.monotonic()-self.last_sample
        if age > 5:
            raise RuntimeError("N300 raw input missing for 5 seconds")
        level = DiagnosticStatus.OK if self.estimator.ready else DiagnosticStatus.WARN
        if self.stale_drops or self.missing_samples:
            level = DiagnosticStatus.WARN
        if age > .5:
            level = DiagnosticStatus.ERROR
        info = dict(received=self.received, published=self.published, stale_drops=self.stale_drops,
                    time_resets=self.estimator.resets, missing_input_samples=self.missing_samples,
                    duplicates=self.estimator.duplicates,
                    ready=self.estimator.ready, rate_hz=self.estimator.rate_hz,
                    eskf_revision=ESKF_REVISION, age_s=age, preview_hz=self.preview_hz,
                    input_transport=self.input_transport)
        info.update(eskf_backend=getattr(self.estimator.filter,'backend','numpy'),
                    backend_error=getattr(self.estimator.filter,'backend_error',''))
        status = DiagnosticStatus(level=level,name="n300/eskf",message=self.estimator.note,hardware_id="n300_link_rfu")
        status.values = [KeyValue(key=k,value=json.dumps(v)) for k,v in info.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diag.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = FilterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
