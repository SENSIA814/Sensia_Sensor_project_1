"""S600 Python API: independent subscription objects selected by alias or serial."""
import argparse
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Image, Imu, PointCloud2, CameraInfo
from tf2_msgs.msg import TFMessage
from diagnostic_msgs.msg import DiagnosticArray
from d457_camera.wire import image_array, cloud_array
from .config import resolve, binding_id
from .streams import STREAM_TOPICS, supports


class CameraClient(Node):
    backend = None

    def __init__(self, camera, streams=None):
        self.camera = resolve(camera)
        if self.backend is not None and self.camera.get("backend", "realsense") != self.backend:
            raise ValueError(f"{camera} is not a registered {self.backend} camera")
        self.selected_streams = None if streams is None else frozenset(streams)
        super().__init__(self.camera["alias"] + "_python_" + uuid.uuid4().hex[:8])
        self.prefix = self.camera["namespace"] + "/"
        self.latest, self.sequences, self.subscriptions_by_topic = {}, {}, {}
        self.received = {}
        topics = {}
        for stream, topic in STREAM_TOPICS.items():
            if not supports(self.camera, stream):
                continue
            if stream in ('gyro', 'accel', 'imu'):
                topics[topic] = Imu
            elif stream == 'pointcloud':
                topics[topic] = PointCloud2
            else:
                topics[topic] = Image
                topics[topic.rsplit('/', 1)[0] + '/camera_info'] = CameraInfo
        for name, cls in topics.items():
            self._subscribe(name, cls)
        self.create_timer(2., self.discover)
        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._tf = self.create_subscription(TFMessage, "/tf_static", self._transforms, latched)
        self._diagnostics = self.create_subscription(DiagnosticArray, "/diagnostics", self._health,
            qos_profile_sensor_data)
        self.discover()

    def _transforms(self, msg):
        msg.transforms = [t for t in msg.transforms if t.child_frame_id.startswith(self.camera["alias"] + "_")]
        if msg.transforms:
            self._receive("tf_static", msg)

    def _health(self, msg):
        identity = binding_id(self.camera)
        alias_match = self.camera.get('backend', 'realsense') == 'realsense'
        msg.status = [s for s in msg.status if s.hardware_id == identity or
                      (alias_match and self.camera["alias"] + ":" in s.name)]
        if msg.status:
            self._receive("diagnostics", msg)

    def _subscribe(self, suffix, cls):
        if self.selected_streams is not None and suffix not in self.selected_streams:
            return
        if suffix in self.subscriptions_by_topic:
            return
        qos = qos_profile_sensor_data
        if cls is Imu and self.camera.get("backend") == "oak":
            # DepthAI transfers bursts of IMU reports in each hardware packet.
            qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        elif suffix.endswith("imu_info") or suffix.startswith("extrinsics/"):
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions_by_topic[suffix] = self.create_subscription(cls, self.prefix + suffix,
            lambda msg, name=suffix: self._receive(name, msg), qos)

    def discover(self):
        for name, types in self.get_topic_names_and_types():
            if name.startswith(self.prefix) and types:
                self._subscribe(name[len(self.prefix):], get_message(types[0]))

    def _receive(self, key, msg):
        self.latest[key] = msg
        self.sequences[key] = self.sequences.get(key, 0) + 1
        self.received[key] = time.monotonic()

    def fresh(self, key="color/image_raw", max_age=.5):
        return key in self.received and time.monotonic()-self.received[key] <= max_age

    def poll(self, timeout=.1):
        rclpy.spin_once(self, timeout_sec=timeout)
        return dict(self.latest)

    def image(self, name="color/image_raw"):
        """Copy the original full resolution image, including uint16 depth in mm."""
        return image_array(self.latest[name]).copy()

    def points(self, max_points=400000):
        """XYZ metres and RGB 0..255; untextured clouds use a display colour."""
        return cloud_array(self.latest["depth/color/points"], max_points)


def main(client_type=CameraClient, default_camera=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", required=default_camera is None, default=default_camera)
    parser.add_argument("--seconds", type=float, default=0)
    args = parser.parse_args()
    rclpy.init()
    camera = None
    start = last = time.monotonic()
    try:
        camera = client_type(args.camera)
        while rclpy.ok() and (not args.seconds or time.monotonic() - start < args.seconds):
            camera.poll(.05)
            if time.monotonic() - last > 1:
                print(camera.camera["alias"], camera.sequences, flush=True)
                last = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        if camera is not None:
            camera.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
