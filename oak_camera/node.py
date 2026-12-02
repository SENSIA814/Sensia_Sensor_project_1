"""OAK-D Pro ROS 2 adapter. One process owns exactly one registered MXID."""
import argparse
from array import array
import json
import os
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster
import yaml

from realsense_multi.config import resolve, camera_paths, atomic_write
from .capture import (SUFFIX, INFO, ENCODING, IMU_HZ, calibration, build_pipeline,
                      Projector, ImuJoin, nanoseconds, quaternion, requested_rates)


def ros_time(ns):
    seconds, nanos = divmod(ns, 1_000_000_000)
    return Time(sec=int(seconds), nanosec=int(nanos))


def camera_info(opt):
    k = opt.k
    p = np.zeros((3, 4), dtype=np.float64)
    p[:, :3] = k
    distortion = opt.distortion
    return CameraInfo(width=opt.size[0], height=opt.size[1],
                      k=k.ravel().tolist(), d=distortion.tolist(),
                      r=np.eye(3).ravel().tolist(), p=p.ravel().tolist(),
                      distortion_model="rational_polynomial" if len(distortion) > 5 else "plumb_bob")


def image_message(frame, header, encoding, size):
    if encoding == "rgb8":
        # ColorCamera.video emits NV12. Convert only if a ROS image is requested.
        pixels = cv2.cvtColor(frame.getFrame(), cv2.COLOR_YUV2RGB_NV12)
    else:
        pixels = frame.getFrame()
    width, height = size
    required_shape = (height, width, 3) if encoding == "rgb8" else (height, width)
    expected_type = np.uint16 if encoding == "16UC1" else np.uint8
    if pixels.shape != required_shape or pixels.dtype != expected_type:
        raise ValueError(f"Unexpected {encoding} raster: {pixels.shape}, {pixels.dtype}")
    msg = Image(header=header, width=width, height=height, encoding=encoding,
                step=width * (3 if encoding == "rgb8" else 1) * pixels.itemsize)
    msg.data = array("B", pixels.tobytes())
    return msg


def cloud_message(header, xyz):
    fields = [PointField(name=n, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(("x", "y", "z"))]
    msg = PointCloud2(header=header, height=1, width=len(xyz), fields=fields,
                      point_step=12, row_step=12 * len(xyz), is_dense=True)
    msg.data = array("B", xyz.tobytes())
    return msg


def imu_message(header, gyro=None, accel=None):
    msg = Imu(header=header)
    msg.orientation_covariance[0] = -1.
    if gyro is None:
        msg.angular_velocity_covariance[0] = -1.
    else:
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
    if accel is None:
        msg.linear_acceleration_covariance[0] = -1.
    else:
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
    return msg


class OakCamera(Node):
    def __init__(self, camera, device, dai):
        super().__init__(camera["alias"], namespace="/camera")
        self.camera = camera
        self.paths = camera_paths(camera)
        self.binding = camera["serial"]
        if camera.get("backend") != "oak" or device.getDeviceInfo().getMxId() != self.binding:
            raise RuntimeError("Bound OAK MXID does not match the open device")
        self.device = device
        requested = yaml.safe_load(self.paths["config"].read_text()) or {}
        settings = requested.get("ros__parameters", requested)
        wanted_rgb, wanted_stereo = requested_rates(settings)
        usb = device.getUsbSpeed().name
        rgb_fps, stereo_fps = wanted_rgb, wanted_stereo
        if usb not in ("SUPER", "SUPER_PLUS"):
            rgb_fps, stereo_fps = min(rgb_fps, 10.), min(stereo_fps, 10.)
        imu_type = device.getConnectedIMU()
        has_imu = bool(imu_type and imu_type.upper() not in ("NONE", "UNKNOWN"))
        self.optics, transforms, lens_position = calibration(dai, device, camera["alias"])
        self.projector = Projector(self.optics["depth"])
        self.imu_frame = camera["alias"] + "_imu_native_frame"
        self.join = ImuJoin()
        self.report_ns = {}
        config = {"mxid": self.binding, "fps": stereo_fps, "rgb_fps": rgb_fps,
                  "imu_hz": IMU_HZ if has_imu else 0}
        for key, value in config.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        self.add_on_set_parameters_callback(self.check_clock)
        cv2.setNumThreads(1)
        self.pipeline, streams = build_pipeline(dai, stereo_fps, has_imu, self.optics["depth"].k,
                                               lens_position, rgb_fps=rgb_fps)
        device.startPipeline(self.pipeline)
        self.queues = {key: device.getOutputQueue(key, maxSize=8, blocking=False) for key in streams}
        # getTimestamp() is in the host-synchronised DAI steady clock domain,
        # including each individual IMU report before USB batching.
        before = nanoseconds(dai.Clock.now())
        wall_ns = self.get_clock().now().nanoseconds
        after = nanoseconds(dai.Clock.now())
        self.clock_offset = wall_ns - (before + after) // 2
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.images = {key: self.create_publisher(Image, "~/" + suffix, qos) for key, suffix in SUFFIX.items()}
        self.infos = {key: self.create_publisher(CameraInfo, "~/" + suffix, qos) for key, suffix in INFO.items()}
        self.calibrations = {key: camera_info(opt) for key, opt in self.optics.items()}
        self.cloud = self.create_publisher(PointCloud2, "~/depth/color/points", qos)
        imu_qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.imu_pubs = {key: self.create_publisher(Imu, "~/" + topic, imu_qos)
                         for key, topic in (("gyro", "gyro/sample"), ("accel", "accel/sample"),
                                            ("imu", "imu"))} if has_imu else {}
        self.status_pub = self.create_publisher(String, "~/status", 2)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 2)
        self.tf = StaticTransformBroadcaster(self)
        self.send_transforms(transforms)
        has_pc_extrinsics = self.send_depth_extrinsics(transforms)
        caps = dict(color=True, depth=True, infra1=True, infra2=True, aligned_depth=True,
                    pointcloud=True, color_extrinsics=has_pc_extrinsics, gyro=has_imu, accel=has_imu, imu=has_imu)
        profiles = {key: {"width": opt.size[0], "height": opt.size[1],
                          "fps": rgb_fps if key == "color" else stereo_fps,
                          "encoding": ENCODING[key], "frame_id": opt.frame}
                    for key, opt in self.optics.items()}
        info = json.loads(self.paths["inventory"].read_text()) if self.paths["inventory"].exists() else {}
        dev_info = dict(info.get("device", {}), mxid=self.binding, name=device.getDeviceName(),
                        usb_speed=usb, imu=imu_type, depthai_version=dai.__version__)
        info.update(backend="oak", device=dev_info, capabilities=caps, profiles=profiles)
        atomic_write(self.paths["inventory"], json.dumps(info, indent=2))
        self.startup = dict(calibration_lens_position=lens_position, backend="oak", camera=camera["alias"], mxid=self.binding, usb=usb,
                            device=dev_info, capabilities=caps, profiles=profiles, active_config=config,
                            pid=os.getpid(), timestamp_source="DepthAI host-synchronised acquisition",
                            fallbacks=[{"parameter": name, "requested": want, "active": actual,
                                        "reason": usb + " bandwidth"}
                                       for name, want, actual in (("rgb_fps", wanted_rgb, rgb_fps),
                                                                  ("fps", wanted_stereo, stereo_fps))
                                       if want != actual],
                            started_at=time.time())
        self.started = time.monotonic()
        self.frames = {k: 0 for k in (*SUFFIX, *self.imu_pubs)}
        self.last = {}
        self.seq = {}
        self.drops = {k: 0 for k in SUFFIX}
        self.cloud_count = 0
        self.last_snapshot = 0.
        self.was_online = None
        self.create_timer(.01, self.drain)
        self.create_timer(1., self.health)

    @staticmethod
    def check_clock(parameters):
        for param in parameters:
            if param.name == "use_sim_time" and param.value:
                return SetParametersResult(successful=False, reason="Physical acquisition uses the S600 wall clock")
        return SetParametersResult(successful=True)

    def send_transforms(self, optics_to_color):
        alias = self.camera["alias"]
        color = self.optics["color"].frame
        entries = [(alias + "_link", color, (0., 0., 0.), (-.5, .5, -.5, .5))]
        for child, (rotation, xyz) in optics_to_color.items():
            entries.append((color, child, xyz, quaternion(rotation)))
        messages = []
        for parent, child, xyz, xyzw in entries:
            msg = TransformStamped()
            msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), parent
            msg.child_frame_id = child
            tf = msg.transform
            tf.translation.x, tf.translation.y, tf.translation.z = (float(v) for v in xyz)
            tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = (float(v) for v in xyzw)
            messages.append(msg)
        self.tf.sendTransform(messages)

    def send_depth_extrinsics(self, transforms):
        # The existing PC point-cloud viewer consumes this wire type. On a
        # ROS installation without the RealSense message package the same
        # calibrated transform remains available in /tf_static.
        try:
            from realsense2_camera_msgs.msg import Extrinsics
        except ImportError:
            self.get_logger().info("Optional depth_to_color message unavailable. Use the optical frames in /tf_static.")
            return False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.extrinsics = self.create_publisher(Extrinsics, "~/extrinsics/depth_to_color", qos)
        depth_frame = self.optics["depth"].frame
        rotation, translation = transforms[depth_frame]
        msg = Extrinsics()
        msg.rotation = rotation.flatten(order="F").tolist()
        msg.translation = translation.tolist()
        self.extrinsics.publish(msg)
        return True

    def header(self, ns, frame):
        return Header(stamp=ros_time(self.clock_offset + ns), frame_id=frame)

    def handle_image(self, key, frame, now):
        seq = frame.getSequenceNum()
        previous = self.seq.get(key)
        if previous is not None and seq > previous:
            self.drops[key] += seq - previous - 1
        self.seq[key] = seq
        self.frames[key] += 1
        self.last[key] = now
        opt = self.optics[key]
        if (frame.getWidth(), frame.getHeight()) != opt.size:
            raise ValueError(f"{key} negotiated dimensions differ from EEPROM projection: "
                             f"{frame.getWidth()}x{frame.getHeight()} vs {opt.size}")
        header = self.header(nanoseconds(frame.getTimestamp()), opt.frame)
        if self.images[key].get_subscription_count():
            self.images[key].publish(image_message(frame, header, ENCODING[key], opt.size))
        if self.infos[key].get_subscription_count():
            info = self.calibrations[key]
            info.header = header
            self.infos[key].publish(info)
        if key == "depth" and self.cloud.get_subscription_count():
            self.cloud.publish(cloud_message(header, self.projector.xyz(frame.getFrame())))
            self.cloud_count += 1

    def handle_imu(self, batch, now):
        for packet in batch.packets:
            for key, report in (("accel", packet.acceleroMeter), ("gyro", packet.gyroscope)):
                ns = nanoseconds(report.getTimestamp())
                if ns <= self.report_ns.get(key, 0):
                    continue
                self.report_ns[key] = ns
                sample = (float(report.x), float(report.y), float(report.z))
                getattr(self.join, key).append((ns, sample))
                self.last[key] = now
                self.frames[key] += 1
                pub = self.imu_pubs[key]
                if pub.get_subscription_count():
                    pub.publish(imu_message(self.header(ns, self.imu_frame), **{key: sample}))
            for ns, gyro, accel in self.join.joined():
                self.frames["imu"] += 1
                self.last["imu"] = now
                if self.imu_pubs["imu"].get_subscription_count():
                    self.imu_pubs["imu"].publish(imu_message(self.header(ns, self.imu_frame), gyro, accel))

    def drain(self):
        now = time.monotonic()
        for key, queue in self.queues.items():
            for frame in queue.tryGetAll():
                if key == "imu":
                    self.handle_imu(frame, now)
                else:
                    self.handle_image(key, frame, now)

    def health(self):
        now = time.monotonic()
        age = {k: now - self.last[k] if k in self.last else None for k in self.frames}
        stale = [k for k, dt in age.items() if dt is None or dt > 2.]
        online = not stale
        status = dict(self.startup, online=online, frames=self.frames, age_s=age,
                      sequence_gaps=self.drops, clouds_published=self.cloud_count)
        self.status_pub.publish(String(data=json.dumps(status)))
        if online != self.was_online or now - self.last_snapshot >= 10:
            atomic_write(self.paths["status"], json.dumps(status, indent=2))
            self.was_online, self.last_snapshot = online, now
        diag = DiagnosticStatus(name=self.camera["alias"] + ": OAK capture", hardware_id=self.binding,
                                level=DiagnosticStatus.OK if online else DiagnosticStatus.ERROR,
                                message="Streaming" if online else "Stale: " + ", ".join(stale),
                                values=[KeyValue(key=k, value=json.dumps(v))
                                        for k, v in status.items() if k not in ("profiles", "device")])
        self.diag_pub.publish(DiagnosticArray(header=Header(stamp=self.get_clock().now().to_msg()),
                                              status=[diag]))
        missing = [k for k in self.frames if now - self.last.get(k, self.started) > 12]
        if missing:
            raise RuntimeError("OAK capture timeout: " + ", ".join(missing))


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", required=True)
    parsed = parser.parse_args(args)
    camera = resolve(parsed.camera)
    if camera.get("backend") != "oak":
        raise ValueError("Selected registry entry does not have the oak backend")
    import depthai as dai
    if not dai.__version__.startswith("2.30."):
        raise RuntimeError("Expected depthai 2.30.x; installed " + dai.__version__)
    status_path = camera_paths(camera)["status"]
    lifecycle = dict(backend="oak", camera=camera["alias"], mxid=camera["serial"],
                     pid=os.getpid(), online=False, started_at=time.time())
    atomic_write(status_path, json.dumps(dict(lifecycle, state="starting")))
    rclpy.init(args=[])
    try:
        with dai.Device(dai.DeviceInfo(camera["serial"])) as device:
            node = OakCamera(camera, device, dai)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                node.destroy_node()
    except Exception as exc:
        lifecycle["error"] = str(exc)
        raise
    finally:
        atomic_write(status_path, json.dumps(dict(lifecycle, state="stopped", stopped_at=time.time())))
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
