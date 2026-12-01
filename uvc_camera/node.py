"""One UVC capture owner per process, with ROS image/control/diagnostic interfaces."""
import argparse
from array import array
from collections import deque
import json
import os
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor, IntegerRange, SetParametersResult
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import String
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import yaml

from realsense_multi.config import resolve, camera_paths, atomic_write, binding_id
from .device import inspect, ctl, parse_controls, profile_tuple, validate_control, apply_controls, startup_controls
from .mjpeg import jpeg_bytes, decode_rgb


class UVCCamera(Node):
    def __init__(self, camera):
        super().__init__(camera["alias"], namespace="/camera")
        self.camera = camera
        self.paths = camera_paths(camera)
        self.device = camera["device_path"]
        self.info = json.loads(self.paths["inventory"].read_text())
        self.schema = self.info["controls"]
        self.settings = yaml.safe_load(self.paths["config"].read_text())
        profile_tuple(self.settings["color_profile"], self.info["profiles"])
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.reopen = threading.Event()
        self.received = deque(maxlen=120)
        self.frames = 0
        self.raw_published = self.jpeg_published = self.software_decodes = 0
        self.capture_backend = 'initializing'
        self.last_frame = self.read_started = 0.
        self.error = "Waiting for camera"
        self.active_profile = ""
        self.frame_id = camera["alias"] + "_color_optical_frame"
        self.hardware_controls = {}
        for key, value in {"device_path": self.device, "hardware_id": binding_id(camera),
                "frame_id": self.frame_id, "pixel_format": "MJPG"}.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True,
                description="Fixed camera identity / capture format"))
        choices = [f'{p["width"]},{p["height"]},{int(p["fps"])}' for p in self.info["profiles"] if p["format"] == "MJPG"]
        self.declare_parameter("color_profile", self.settings["color_profile"],
            ParameterDescriptor(description="MJPEG width,height,fps: " + " / ".join(choices) +
                "; applying reopens only this camera"))
        for key, schema in self.schema.items():
            value = self.settings.get(key, schema.get("value", 0))
            if schema["type"] == "bool": value = bool(value)
            self.settings[key] = value
            ranges = [] if schema["type"] == "bool" else [IntegerRange(
                from_value=schema.get("min", 0), to_value=schema.get("max", 1), step=schema.get("step", 1))]
            description = "V4L2 " + key
            if schema["menu"]: description += "; " + json.dumps(schema["menu"])
            if key == "exposure_time_absolute": description += "; 100 us; requires auto_exposure=1"
            if key == "white_balance_temperature": description += "; kelvin; requires white_balance_automatic=false"
            self.declare_parameter(key, value, ParameterDescriptor(description=description,
                read_only=schema["read_only"], integer_range=ranges))
        self.add_on_set_parameters_callback(self.set_controls)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.images = self.create_publisher(Image, "~/color/image_raw", qos)
        self.compressed = self.create_publisher(CompressedImage, "~/color/image_raw/compressed", qos)
        self.intrinsics = self.create_publisher(CameraInfo, "~/color/camera_info", qos)
        self.status_pub = self.create_publisher(String, "~/status", 2)
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 2)
        self.tf = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = camera["alias"] + "_link"
        transform.child_frame_id = self.frame_id
        transform.transform.rotation.x = -.5
        transform.transform.rotation.y = .5
        transform.transform.rotation.z = -.5
        transform.transform.rotation.w = .5
        self.tf.sendTransform(transform)
        self.create_timer(1., self.health)
        self.thread = threading.Thread(target=self.capture, daemon=True)
        self.thread.start()

    def set_controls(self, parameters):
        changes = {p.name: p.value for p in parameters}
        with self.lock:
            previous = dict(self.settings)
            proposed = {**previous, **changes}
            applied = {}
            attempted = False
            try:
                for key, value in changes.items():
                    if key == "color_profile": profile_tuple(value, self.info["profiles"])
                    elif key in self.schema:
                        validate_control(key, value, self.schema, proposed)
                        applied[key] = value
                    else: raise ValueError("Unsupported or read-only parameter: " + key)
                if applied:
                    inspect(self.camera)
                    attempted = True
                    apply_controls(self.device, applied)
            except Exception as exc:
                if attempted:
                    try: apply_controls(self.device, {k: previous[k] for k in applied})
                    except Exception: pass
                return SetParametersResult(successful=False, reason=str(exc))
            self.settings.update(changes)
            if "color_profile" in changes and changes["color_profile"] != self.active_profile:
                self.reopen.set()
            return SetParametersResult(successful=True)

    def camera_info(self, width, height):
        """Zero intrinsics explicitly represent uncalibrated hardware in ROS."""
        msg = CameraInfo(width=width, height=height, distortion_model="plumb_bob")
        return msg

    def capture(self):
        cv2.setNumThreads(1)
        while not self.stop.is_set():
            cap = None
            try:
                inventory = inspect(self.camera)
                with self.lock:
                    settings = dict(self.settings)
                    self.reopen.clear()
                width, height, fps = profile_tuple(settings["color_profile"], inventory["profiles"])
                cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
                if not cap.isOpened(): raise RuntimeError("Cannot open the bound UVC camera")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                cap.set(cv2.CAP_PROP_FPS, fps)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
                # OpenCV V4L2 supports returning the original MJPEG buffer.
                # This leaves the USB capture profile unchanged at 60 Hz.
                raw_mjpeg=cap.set(cv2.CAP_PROP_CONVERT_RGB,0)
                self.capture_backend='v4l2-mjpeg-passthrough' if raw_mjpeg else 'opencv-bgr-fallback'
                reported = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                    round(cap.get(cv2.CAP_PROP_FPS)))
                if reported != (width, height, fps):
                    raise RuntimeError(f"Camera negotiated unexpected profile {reported}")
                with self.lock:
                    current_controls = {k: v for k, v in self.settings.items()
                        if k in self.schema and not self.schema[k]["read_only"]}
                    for group in startup_controls(current_controls):
                        apply_controls(self.device, group)
                inventory["controls"] = parse_controls(ctl(self.device, "--list-ctrls-menus"))
                atomic_write(self.paths["inventory"], json.dumps(inventory, indent=2))
                self.active_profile = settings["color_profile"]
                self.last_frame = 0.
                calibration = self.camera_info(width, height)
                first = True
                while not self.stop.is_set() and not self.reopen.is_set():
                    self.read_started = time.monotonic()
                    ok, captured = cap.read()
                    self.read_started = 0.
                    if not ok: raise RuntimeError("UVC frame read failed; retrying bound port")
                    # Timestamp is the host receipt time, not a hardware trigger time.
                    stamp = self.get_clock().now().to_msg()
                    # Some OpenCV builds accept CONVERT_RGB but still return BGR.
                    if captured.shape==(height,width,3):
                        raw_mjpeg=False; self.capture_backend='opencv-bgr-fallback'
                    raw=jpeg_bytes(captured) if raw_mjpeg else None
                    if self.compressed.get_subscription_count():
                        if raw is None:
                            ok,jpeg=cv2.imencode('.jpg',captured,[cv2.IMWRITE_JPEG_QUALITY,90])
                            if not ok: raise RuntimeError('Fallback JPEG encode failed')
                            raw=jpeg.tobytes()
                        msg=CompressedImage(format='rgb8; jpeg compressed bgr8',data=array('B',raw))
                        msg.header.stamp,msg.header.frame_id=stamp,self.frame_id
                        self.compressed.publish(msg);self.jpeg_published+=1
                    if self.images.get_subscription_count():
                        if raw_mjpeg:
                            rgb=decode_rgb(raw,width,height);self.software_decodes+=1
                        else:
                            if captured.shape!=(height,width,3): raise RuntimeError('Unexpected image shape')
                            rgb=cv2.cvtColor(captured,cv2.COLOR_BGR2RGB)
                        msg = Image(height=height, width=width, encoding="rgb8", is_bigendian=0, step=width*3)
                        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
                        msg.data = array("B", rgb.tobytes())
                        self.images.publish(msg);self.raw_published+=1
                    calibration.header.stamp,calibration.header.frame_id=stamp,self.frame_id
                    self.intrinsics.publish(calibration)
                    self.last_frame = time.monotonic()
                    self.received.append(self.last_frame)
                    self.frames += 1
                    self.error = ""
                    if first:
                        self.write_status()
                        self.get_logger().info(f"Streaming {self.device}: MJPEG {self.active_profile}, ROS rgb8")
                        first = False
            except Exception as exc:
                self.error = str(exc)
                self.get_logger().warning(self.error)
            finally:
                self.read_started = 0.
                if cap is not None: cap.release()
            if not self.reopen.is_set(): self.stop.wait(2.)

    def write_status(self):
        with self.lock: settings = dict(self.settings)
        active = {**settings, "enable_color": True, "rgb_camera.color_profile": self.active_profile}
        atomic_write(self.paths["status"], json.dumps({"namespace": self.camera["namespace"],
            "serial": self.camera["serial"], "binding": self.device, "backend": "uvc",
            "started_at": time.time(), "active_config": active, "fallbacks": [],
            "calibrated": False, "timestamp_source": "S600 host receipt"}, indent=2))

    def health(self):
        now = time.monotonic()
        if self.read_started and now - self.read_started > 10:
            self.get_logger().error("Capture blocked for 10 seconds; restarting this camera process")
            os._exit(1)
        recent = [t for t in list(self.received) if now-t < 2.]
        fps = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0.
        online = bool(self.last_frame and now-self.last_frame < 2. and not self.error)
        if online:
            try: self.hardware_controls = parse_controls(ctl(self.device, "--list-ctrls-menus"))
            except Exception as exc: self.get_logger().warning(str(exc))
        status = {"camera": self.camera["alias"], "binding": self.device, "online": online,
            "frames": self.frames, "fps": fps, "active_profile": self.active_profile,
            "capture_backend":self.capture_backend,"raw_published":self.raw_published,
            "jpeg_published":self.jpeg_published,"software_decodes":self.software_decodes,
            "calibrated": False, "timestamp_source": "S600 host receipt", "error": self.error,
            "frame_age": max(0.,now-self.last_frame) if self.last_frame else None,
            "controls": self.hardware_controls}
        self.status_pub.publish(String(data=json.dumps(status)))
        expected = int(self.active_profile.split(",")[-1]) if self.active_profile else 0
        slow = online and self.frames>120 and fps<expected*.7
        level = DiagnosticStatus.WARN if slow else DiagnosticStatus.OK if online else DiagnosticStatus.ERROR
        message = "Streaming below requested frame rate" if slow else "Streaming; intrinsics uncalibrated"
        diagnostic = DiagnosticStatus(level=level,
            name=self.camera["alias"] + ": RGB capture", hardware_id=binding_id(self.camera),
            message=message if online else self.error or "No fresh frames",
            values=[KeyValue(key=k, value=str(v)) for k,v in status.items() if k != "controls"])
        message = DiagnosticArray(status=[diagnostic])
        message.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(message)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("camera")
    args = parser.parse_args()
    camera = resolve(args.camera)
    if camera.get("backend") != "uvc": raise ValueError("Not a UVC camera")
    rclpy.init()
    node = UVCCamera(camera)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        node.thread.join(3.)
        if node.thread.is_alive(): os._exit(0)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__": main()
