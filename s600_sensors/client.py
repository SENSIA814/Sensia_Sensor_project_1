"""Subscription-only Python API. These objects never open serial/UDP/USB."""
from collections import deque
import json
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu, PointCloud2, MagneticField, Temperature, FluidPressure
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String
from .cloud import point_records


class SensorClient(Node):
    def __init__(self, namespace, topics, selected=None):
        super().__init__(namespace.strip("/").replace("/", "_")+"_client_"+uuid.uuid4().hex[:8])
        self.namespace = "/" + namespace.strip("/")
        self.latest, self.sequences, self.received, self.times = {}, {}, {}, {}
        self.subs = []
        # Absorb short image-deserialization/GIL bursts without reducing the
        # sensor rate. Best Effort compatibility stays the same; history is
        # bounded (256 ms at 500 Hz), and headers retain source timestamps.
        qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        for name, cls in topics.items():
            if selected is not None and name not in selected:
                continue
            self.subs.append(self.create_subscription(cls, self.namespace+"/"+name,
                lambda msg, key=name: self._receive(key, msg), qos))

    def _receive(self, key, msg):
        now = time.monotonic()
        self.latest[key] = msg
        self.sequences[key] = self.sequences.get(key, 0) + 1
        self.received[key] = now
        self.times.setdefault(key, deque(maxlen=1500)).append(now)

    def poll(self, timeout=.05):
        rclpy.spin_once(self, timeout_sec=timeout)
        return dict(self.latest)

    def age(self, key):
        return time.monotonic()-self.received[key] if key in self.received else None

    def fresh(self, key, max_age=.5):
        age = self.age(key)
        return age is not None and age <= max_age

    def rates(self):
        now = time.monotonic()
        result = {}
        for key, rows in self.times.items():
            recent = [t for t in rows if now-t < 2]
            hz = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent) > 1 else 0.
            result[key] = dict(hz=hz, count=self.sequences[key], age=now-self.received[key])
        return result

    def json(self, key="sample"):
        return json.loads(self.latest[key].data)


class N300Client(SensorClient):
    def __init__(self, namespace="/n300", selected=None):
        super().__init__(namespace, dict(imu_raw=Imu, imu=Imu, mag=MagneticField,
            temperature=Temperature, pressure=FluidPressure, raw=String, sample=String,
            diagnostics=DiagnosticArray, filter_diagnostics=DiagnosticArray), selected)


class Mid360Client(SensorClient):
    def __init__(self, namespace="/mid360", selected=None):
        super().__init__(namespace, dict(points=PointCloud2, imu=Imu, diagnostics=DiagnosticArray), selected)

    def points(self):
        """Full structured NumPy array, including tag and per-point timestamps."""
        return point_records(self.latest["points"])


class SensorSuite:
    """Own executor; call spin_once from one thread. close never stops drivers.

    Use individual clients with your own executor in an existing ROS program.
    An empty cameras tuple subscribes only N300/MID360. Explicit camera aliases
    avoid unintentionally copying every full-resolution camera stream.
    """
    def __init__(self, cameras=(), camera_streams=("color/image_raw", "depth/image_rect_raw",
                                                  "color/camera_info", "depth/camera_info")):
        cameras = tuple(cameras)
        if len(cameras) != len(set(cameras)):
            raise ValueError("Camera selectors must be unique")
        self.owns_context = not rclpy.ok()
        if self.owns_context:
            rclpy.init()
        self.executor = SingleThreadedExecutor()
        self.nodes, self.cameras = [], {}
        self.closed = False
        try:
            self.imu = N300Client()
            self.nodes.append(self.imu)
            self.lidar = Mid360Client()
            self.nodes.append(self.lidar)
            if cameras:
                from .camera_proxy import CameraProxy
                for alias in cameras:
                    self.cameras[alias] = CameraProxy(alias, streams=camera_streams)
            for node in self.nodes:
                self.executor.add_node(node)
        except Exception:
            self.close()
            raise

    def spin_once(self, timeout=.02):
        self.executor.spin_once(timeout_sec=timeout)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.executor.shutdown()
        for node in [*self.nodes, *self.cameras.values()]:
            node.destroy_node()
        if self.owns_context and rclpy.ok():
            rclpy.shutdown()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
