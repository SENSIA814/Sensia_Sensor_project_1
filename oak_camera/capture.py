"""DepthAI 2.30 RVC2 pipeline. All geometry uses the unit's EEPROM."""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np


COLOR_SIZE = (640, 360)
MONO_SIZE = (640, 400)
IMU_HZ = 100
SUFFIX = {"color": "color/image_raw", "depth": "depth/image_rect_raw",
          "infra1": "infra1/image_rect_raw", "infra2": "infra2/image_rect_raw",
          "aligned": "aligned_depth_to_color/image_raw"}
INFO = {name: suffix.rsplit("/", 1)[0] + "/camera_info" for name, suffix in SUFFIX.items()}
ENCODING = {"color": "rgb8", "depth": "16UC1", "aligned": "16UC1",
            "infra1": "mono8", "infra2": "mono8"}


def nanoseconds(delta):
    """Integer conversion from DepthAI's host-synchronised steady clock."""
    return (delta.days * 86400 + delta.seconds) * 1_000_000_000 + delta.microseconds * 1000


@dataclass
class Optics:
    frame: str
    size: tuple
    k: np.ndarray
    distortion: np.ndarray


def calibration(dai, device, alias):
    eeprom = device.readCalibration()
    a, b, c = (getattr(dai.CameraBoardSocket, n) for n in ("CAM_A", "CAM_B", "CAM_C"))
    if not {a, b, c} <= set(device.getConnectedCameras()):
        raise RuntimeError("Expected an OAK-D with RGB CAM_A and mono CAM_B/CAM_C")
    if eeprom.getStereoLeftCameraId() != b or eeprom.getStereoRightCameraId() != c:
        raise ValueError("EEPROM stereo socket order does not match CAM_B/C")
    color_k = np.array(eeprom.getCameraIntrinsics(a, *COLOR_SIZE), dtype=np.float64)
    right_k = np.array(eeprom.getCameraIntrinsics(c, *MONO_SIZE), dtype=np.float64)
    for k in (right_k, color_k):
        if k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
            raise ValueError("Invalid camera intrinsics in EEPROM")
    distortion = np.asarray(eeprom.getDistortionCoefficients(a), dtype=np.float64)
    # EEPROM stores up to fourteen OpenCV coefficients. The usual OAK-D
    # calibration leaves the thin-prism and tilt terms zero.
    if len(distortion) > 8 and not np.any(distortion[8:]):
        distortion = distortion[:8]
    color = Optics(alias + "_color_optical_frame", COLOR_SIZE, color_k,
                   distortion)
    left = Optics(alias + "_infra1_optical_frame", MONO_SIZE, right_k, np.zeros(5))
    right = Optics(alias + "_depth_optical_frame", MONO_SIZE, right_k, np.zeros(5))
    optics = dict(color=color, aligned=color, infra1=left, infra2=right, depth=right)
    transforms = {}
    for socket, opt, rotation in (
        (b, left, eeprom.getStereoLeftRectificationRotation()),
        (c, right, eeprom.getStereoRightRectificationRotation()),
    ):
        to_color = np.array(eeprom.getCameraExtrinsics(socket, a, False), dtype=np.float64)
        # DepthAI sources are physical camera coordinates in cm. ROS children
        # here are *rectified* optical coordinates in metres.
        transforms[opt.frame] = (to_color[:3, :3] @ np.asarray(rotation).T,
                                 to_color[:3, 3] * .01)
    return optics, transforms, eeprom.getLensPosition(a)


def requested_rates(settings):
    """Legacy configurations use fps for both sensors. New installs default to 60/30."""
    stereo_fps = settings.get("fps", 30)
    rgb_fps = settings.get("rgb_fps", settings.get("fps", 60))
    for name, value, maximum in (("rgb_fps", rgb_fps, 60), ("fps", stereo_fps, 30)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not 1 <= value <= maximum:
            raise ValueError(f"OAK {name} must be in [1, {maximum}]")
    return float(rgb_fps), float(stereo_fps)


def build_pipeline(dai, fps, has_imu, right_k=None, lens_position=None, *, rgb_fps=None):
    pipeline = dai.Pipeline()
    color = pipeline.create(dai.node.ColorCamera)
    color.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    color.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    color.setFps(fps if rgb_fps is None else rgb_fps)
    color.setIspScale(1, 3)
    color.setVideoSize(*COLOR_SIZE)
    if lens_position:
        color.initialControl.setManualFocus(lens_position)
    stereo = pipeline.create(dai.node.StereoDepth)
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DENSITY)
    stereo.useHomographyRectification(False)
    stereo.setLeftRightCheck(True)
    stereo.setSubpixel(True)
    stereo.setRectifyEdgeFillColor(0)
    stereo.setDepthAlign(dai.RawStereoDepthConfig.AlgorithmControl.DepthAlign.RECTIFIED_RIGHT)
    stereo.setRectificationUseSpecTranslation(False)
    stereo.setDisparityToDepthUseSpecTranslation(False)
    if right_k is not None:
        stereo.setFocalLength(float(right_k[0, 0]))
    for socket, destination in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                                (dai.CameraBoardSocket.CAM_C, stereo.right)):
        mono = pipeline.create(dai.node.MonoCamera)
        mono.setBoardSocket(socket)
        mono.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        mono.setFps(fps)
        mono.out.link(destination)
    align = pipeline.create(dai.node.ImageAlign)
    # Alignment only uses the reference image geometry. Keep full-rate RGB
    # independent of the lower-rate depth input.
    align.inputAlignTo.setBlocking(False)
    align.inputAlignTo.setQueueSize(1)
    stereo.depth.link(align.input)
    color.video.link(align.inputAlignTo)
    outputs = dict(color=color.video, depth=stereo.depth, infra1=stereo.rectifiedLeft,
                   infra2=stereo.rectifiedRight, aligned=align.outputAligned)
    if has_imu:
        imu = pipeline.create(dai.node.IMU)
        imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, IMU_HZ)
        imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_RAW, IMU_HZ)
        imu.setBatchReportThreshold(5)
        imu.setMaxBatchReports(20)
        outputs["imu"] = imu.out
    for name, source in outputs.items():
        output = pipeline.create(dai.node.XLinkOut)
        output.setStreamName(name)
        output.input.setBlocking(False)
        output.input.setQueueSize(4)
        source.link(output.input)
    return pipeline, tuple(outputs)


class Projector:
    """Pinhole rays in the *rectified right optical frame*, metres."""
    def __init__(self, optics):
        w, h = optics.size
        k = optics.k
        yy, xx = np.indices((h, w), dtype=np.float32)
        self.x = (xx - np.float32(k[0, 2])) / np.float32(k[0, 0])
        self.y = (yy - np.float32(k[1, 2])) / np.float32(k[1, 1])

    def xyz(self, depth):
        if depth.dtype != np.uint16 or depth.shape != self.x.shape:
            raise ValueError("Depth frame does not match the calibrated uint16 raster")
        valid = depth != 0
        z = depth[valid].astype(np.float32) * np.float32(.001)
        return np.column_stack((self.x[valid] * z, self.y[valid] * z, z)).astype("<f4", copy=False)


class ImuJoin:
    """Interpolate acceleration at gyro time only between fresh bracketing samples."""
    def __init__(self):
        self.accel = deque(maxlen=40)
        self.gyro = deque(maxlen=40)

    def joined(self):
        while self.gyro and len(self.accel) >= 2:
            stamp, gyro = self.gyro[0]
            if stamp > self.accel[-1][0]:
                break
            self.gyro.popleft()
            while len(self.accel) >= 2 and self.accel[1][0] < stamp:
                self.accel.popleft()
            before, after = self.accel[0], self.accel[1]
            span = after[0] - before[0]
            if before[0] <= stamp <= after[0] and 0 < span <= 30_000_000:
                f = (stamp - before[0]) / span
                yield stamp, gyro, tuple(x + (y - x) * f for x, y in zip(before[1], after[1]))


def quaternion(matrix):
    vector = cv2.Rodrigues(np.asarray(matrix, dtype=np.float64))[0].ravel()
    theta = np.linalg.norm(vector)
    if theta < 1e-10:
        return (0., 0., 0., 1.)
    return tuple(vector * (np.sin(theta / 2) / theta)) + (np.cos(theta / 2),)
