"""V4L2 inventory and controls. No persistent capture handles are opened here."""
import os
from pathlib import Path
import re
import subprocess


def ctl(device, *args):
    result = subprocess.run(["v4l2-ctl", "--device", device, *args],
        capture_output=True, text=True, timeout=6, env={**os.environ, "LC_ALL": "C"})
    if result.returncode:
        raise RuntimeError((result.stderr + result.stdout).strip())
    return result.stdout


def parse_controls(text):
    controls, current = {}, None
    for line in text.splitlines():
        match = re.match(r"\s*(\w+)\s+0x[0-9a-f]+\s+\((\w+)\)\s*:\s*(.*)", line)
        if match:
            name, kind, rest = match.groups()
            current = {"type": kind, "menu": {}, "inactive": "inactive" in rest,
                       "read_only": "read-only" in rest}
            current.update({key: int(value) for key, value in
                re.findall(r"\b(min|max|step|default|value)=(-?\d+)", rest)})
            controls[name] = current
        elif current is not None:
            menu = re.match(r"\s+(-?\d+):\s*(.*)", line)
            if menu:
                current["menu"][int(menu[1])] = menu[2]
    return controls


def parse_profiles(text):
    profiles, fmt, size = [], None, None
    for line in text.splitlines():
        match = re.search(r"\[\d+\]: '([^']+)'", line)
        if match: fmt = match[1]
        match = re.search(r"Size: Discrete (\d+)x(\d+)", line)
        if match: size = (int(match[1]), int(match[2]))
        match = re.search(r"\(([\d.]+) fps\)", line)
        if match and fmt and size:
            profiles.append({"format": fmt, "width": size[0], "height": size[1],
                "fps": float(match[1])})
    return profiles


def inspect(camera):
    device = camera["device_path"]
    resolved = Path(device).resolve(strict=True)
    if not re.fullmatch(r"/dev/video\d+", str(resolved)):
        raise ValueError("Binding does not resolve to a video device")
    properties = subprocess.run(["udevadm", "info", "--query=property", "--name", device],
        capture_output=True, text=True, check=True, timeout=6).stdout
    props = dict(line.split("=", 1) for line in properties.splitlines() if "=" in line)
    actual = props.get("ID_VENDOR_ID", "") + ":" + props.get("ID_MODEL_ID", "")
    if actual != camera["usb_id"]:
        raise ValueError(f"USB device mismatch: expected {camera['usb_id']}, found {actual}")
    serial = props.get("ID_SERIAL_SHORT", "unknown")
    if camera.get("serial") and camera["serial"] != serial:
        raise ValueError("USB hardware serial changed at bound port")
    speed = "unknown"
    node = (Path("/sys/class/video4linux") / resolved.name / "device").resolve()
    for parent in (node, *node.parents):
        if (parent / "speed").exists():
            speed = (parent / "speed").read_text().strip()
            break
    formats = ctl(device, "--list-formats-ext")
    controls = parse_controls(ctl(device, "--list-ctrls-menus"))
    return {"backend": "uvc", "device": {
        "camera_info.name": props.get("ID_MODEL", "UVC RGB Camera"),
        "camera_info.serial_number": serial,
        "camera_info.firmware_version": "Not reported by UVC device",
        "camera_info.usb_type_descriptor": "2.0" if speed == "480" else speed + " Mb/s",
        "binding": device, "resolved_device": str(resolved), "usb_id": actual,
        "usb_speed_mbps": speed, "serial_is_unique": False},
        "profiles": parse_profiles(formats), "controls": controls,
        "v4l2_formats": formats, "v4l2_device": ctl(device, "--all"),
        "udev": props, "calibration": {"calibrated": False,
            "note": "No calibrated intrinsics supplied; CameraInfo K[0]=0."}}


def profile_tuple(value, profiles):
    if not isinstance(value, str) or not re.fullmatch(r"\d+,\d+,\d+", value):
        raise ValueError('color_profile must be a string such as "1280,720,60"')
    values = tuple(map(int, value.split(",")))
    if not any(p["format"] == "MJPG" and
               (p["width"], p["height"], p["fps"]) == values for p in profiles):
        raise ValueError("Unsupported MJPEG profile: " + value)
    return values


def validate_control(name, value, controls, proposed):
    c = controls[name]
    if c["read_only"]:
        raise ValueError("Read-only V4L2 control")
    if c["type"] == "bool":
        if type(value) is not bool: raise ValueError("Expected true / false")
    elif type(value) is not int:
        raise ValueError("Expected integer")
    if not c.get("min", 0) <= int(value) <= c.get("max", 1):
        raise ValueError("Control is outside its hardware range")
    if (int(value) - c.get("min", 0)) % c.get("step", 1):
        raise ValueError("Control does not match hardware step")
    menu = {int(k) for k in c["menu"]}
    if menu and int(value) not in menu:
        raise ValueError("Unsupported menu choice")
    if name == "white_balance_temperature" and proposed.get("white_balance_automatic", True):
        raise ValueError("Set white_balance_automatic=false before manual white balance")
    if name == "exposure_time_absolute" and proposed.get("auto_exposure", 3) != 1:
        raise ValueError("Set auto_exposure=1 before manual exposure (units: 100 us)")


def apply_controls(device, values):
    if not values: return
    ctl(device, "--set-ctrl", ",".join(f"{key}={int(value)}" for key, value in values.items()))
    actual = parse_controls(ctl(device, "--list-ctrls-menus"))
    for key, value in values.items():
        if actual[key]["value"] != int(value):
            raise RuntimeError(f"Hardware did not apply {key}={value}")


def startup_controls(values):
    """Automatic controls must be applied before their manual companions."""
    auto = {k: v for k, v in values.items() if k in ("auto_exposure", "white_balance_automatic")}
    rest = {k: v for k, v in values.items() if k not in auto}
    if values.get("auto_exposure", 3) != 1: rest.pop("exposure_time_absolute", None)
    if values.get("white_balance_automatic", True): rest.pop("white_balance_temperature", None)
    return auto, rest
