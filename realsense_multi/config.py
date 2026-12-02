"""Serial-bound configuration, shared by deployment, clients and the bridge."""
import json
import os
from pathlib import Path
import re
import tempfile

ROOT = Path(__file__).resolve().parent.parent
STATE = Path(os.environ.get("REALSENSE_CONFIG_DIR", str(ROOT / "realsense_config")))
IDENTITY_PARAMETERS = frozenset({"serial_no", "camera_name", "camera_namespace", "tf_prefix",
    "base_frame_id", "usb_port_id", "device_type", "rosbag_filename", "json_file_path",
    "device_path", "video_device", "frame_id", "hardware_id", "pixel_format", "mxid"})


def binding_id(camera):
    """UVC devices may share a factory serial: bind those to a physical USB path."""
    return camera["device_path"] if camera.get("backend") == "uvc" else camera["serial"]


def service_unit(camera):
    prefix = {"realsense": "realsense-camera@", "uvc": "uvc-camera@",
              "oak": "oak-camera@"}[camera.get("backend", "realsense")]
    return prefix + valid_alias(camera["alias"]) + ".service"


def valid_alias(value):
    if not isinstance(value, str) or not re.fullmatch(r"[a-z][a-z0-9_]{0,63}", value):
        raise ValueError("Invalid camera alias")
    return value


def atomic_write(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        try:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            if os.path.exists(f.name):
                os.unlink(f.name)


def validate(cameras):
    aliases, bindings = set(), set()
    for c in cameras:
        alias = valid_alias(c["alias"])
        serial = c["serial"]
        if not isinstance(serial, str) or not re.fullmatch(r"[A-Za-z0-9-]{1,64}", serial):
            raise ValueError("Invalid serial")
        backend = c.get("backend", "realsense")
        if backend not in ("realsense", "uvc", "oak"):
            raise ValueError("Unsupported camera backend")
        identity = binding_id(c)
        if backend == "uvc":
            if not re.fullmatch(r"/dev/v4l/by-path/[A-Za-z0-9_.:-]+-video-index0", identity):
                raise ValueError("UVC cameras require a stable capture path")
            if not re.fullmatch(r"[0-9a-f]{4}:[0-9a-f]{4}", c.get("usb_id", "")):
                raise ValueError("UVC camera requires USB VID:PID")
        if alias in aliases or (backend, identity) in bindings:
            raise ValueError("Camera aliases and hardware bindings must be unique")
        if c["namespace"] != "/camera/" + alias:
            raise ValueError("Namespace must belong exclusively to camera alias")
        aliases.add(alias)
        bindings.add((backend, identity))
    return cameras


def load_registry(directory=STATE):
    return validate(json.loads((Path(directory) / "cameras.json").read_text())["cameras"])


def resolve(selector, directory=STATE):
    found = [c for c in load_registry(directory) if selector in (c["alias"], c["serial"])]
    if len(found) != 1:
        raise ValueError("Unknown or ambiguous camera: " + str(selector))
    return found[0]


def camera_paths(camera, directory=STATE):
    base = Path(directory) / valid_alias(camera["alias"])
    return {"config": base / "camera.yaml", "inventory": base / "inventory.json",
            "runtime": base / "runtime.yaml", "status": base / "status.json"}


def capabilities(inventory):
    profiles = [p for sensor in inventory["sensors"] for p in sensor["profiles"]]
    return {name: any(p["stream"] == "stream." + stream and
                     (index is None or p["index"] == index) for p in profiles)
            for name, stream, index in [("color", "color", None), ("depth", "depth", None),
                ("infra1", "infrared", 1), ("infra2", "infrared", 2),
                ("gyro", "gyro", None), ("accel", "accel", None)]}


def defaults(camera):
    caps = camera["capabilities"]
    params = {"camera_namespace": "camera", "camera_name": camera["alias"],
        "serial_no": camera["serial"], "tf_prefix": "", "base_frame_id": "link",
        "initial_reset": False, "enable_sync": False, "publish_tf": True,
        "tf_publish_rate": 0.0, "diagnostics_period": 1.0,
        "reconnect_timeout": 3.0, "wait_for_device_timeout": -1.0,
        "rgb_camera.color_profile": "640,480,60", "rgb_camera.color_format": "RGB8",
        "depth_module.depth_profile": "640,480,30", "depth_module.depth_format": "Z16",
        "depth_module.infra_profile": "640,480,30", "depth_module.infra1_format": "Y8",
        "depth_module.infra2_format": "Y8", "gyro_fps": 200, "accel_fps": 100,
        "unite_imu_method": 2 if caps["gyro"] and caps["accel"] else 0,
        "align_depth.enable": caps["color"] and caps["depth"],
        "pointcloud__neon_.enable": caps["depth"],
        "pointcloud__neon_.stream_filter": 2 if caps["color"] else 0,
        "pointcloud__neon_.allow_no_texture_points": True}
    params.update({"enable_" + key: value for key, value in caps.items()})
    return params


def runtime_config(camera, saved, inventory):
    """Explicit USB2 fallback; preserve requested startup profiles for USB3 return."""
    params = dict(saved)
    for key in IDENTITY_PARAMETERS:
        params.pop(key, None)
    for key in ("camera_name", "camera_namespace", "serial_no", "tf_prefix", "base_frame_id"):
        params[key] = defaults(camera)[key]
    caps = capabilities(inventory)
    for name, available in caps.items():
        params["enable_" + name] = bool(params.get("enable_" + name, False) and available)
    profiles = [p for s in inventory["sensors"] for p in s["profiles"]]
    usb2 = not inventory["device"].get("camera_info.usb_type_descriptor", "").startswith("3")
    changes = []
    for key, stream, fmt, enabled in [
        ("rgb_camera.color_profile", "color", "rgb8", "color"),
        ("depth_module.depth_profile", "depth", "z16", "depth"),
        ("depth_module.infra_profile", "infrared", "y8", "infra1")]:
        if not params.get("enable_" + enabled):
            continue
        options = {(p["width"], p["height"], p["fps"]) for p in profiles
                   if p["stream"] == "stream." + stream and p["format"] == "format." + fmt}
        requested = tuple(map(int, str(params[key]).split(",")))
        preferred = [(424, 240, 15), (640, 480, 15)] if stream == "color" else [(480, 270, 15), (640, 480, 15)]
        if not usb2 and requested in options:
            continue
        if not usb2:
            preferred = [(640, 480, 60 if stream == "color" else 30), (640, 480, 30)]
        selected = next((p for p in preferred if p in options), None)
        if selected is None:
            candidates = sorted(p for p in options if p[0] <= 640 and p[2] <= 30)
            if not candidates:
                raise ValueError("No compatible profile: " + key)
            selected = candidates[-1]
        params[key] = ",".join(map(str, selected))
        if selected != requested:
            changes.append({"parameter": key, "requested": saved[key], "active": params[key],
                            "reason": "USB2 bandwidth" if usb2 else "device capability"})
    params["align_depth.enable"] = bool(params.get("align_depth.enable") and caps["color"])
    return params, changes
