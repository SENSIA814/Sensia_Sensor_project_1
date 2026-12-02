"""Concurrent end-to-end validation of serials, streams, frames and ROS services."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import time
import cv2
import numpy as np
from d457_camera.transport import Transport, ssh_args
from d457_camera.wire import unpack_zlib
from .config import binding_id, validate
from .streams import acquisition_rates


def check(camera, duration, host, user):
    transport = Transport(host=host, user=user, camera=camera["alias"], preview_fps=8)
    start = time.monotonic()
    counts, images, frames, errors = Counter(), {}, set(), []
    state, hello, cloud = {}, {}, {}
    try:
        transport.connect()
        while time.monotonic() - start < duration and not transport.eof:
            for header, payload in transport.poll(.05):
                kind = header["type"]
                topic = header.get("topic", kind)
                counts[topic] += 1
                if kind in ("hello", "state"):
                    obj = json.loads(unpack_zlib(payload))
                    if kind == "hello": hello = obj
                    else: state = obj
                elif kind == "image":
                    frame = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_UNCHANGED)
                    if frame is None: raise ValueError("Image decode failed")
                    images[topic] = {"shape": list(frame.shape), "dtype": str(frame.dtype),
                        "nonzero_fraction": float(np.count_nonzero(frame) / frame.size)}
                    if frame.ndim == 3:
                        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                        images[topic].update(gray_mean=float(gray.mean()),
                            gray_p99=float(np.percentile(gray, 99)))
                    frames.add(header["frame"])
                elif kind == "cloud":
                    points = np.frombuffer(unpack_zlib(payload), "<f4").reshape(header["shape"])
                    if not np.isfinite(points).all(): raise ValueError("Nonfinite cloud")
                    cloud = {"points": len(points), "source_points": header["source_points"]}
                    frames.add(header["frame"])
                if "topic" in header and not topic.startswith(camera["namespace"] + "/"):
                    raise ValueError("Cross-camera packet: " + topic)
    except Exception as exc:
        errors.append(repr(exc))
    finally:
        transport.close()
    backend = camera.get("backend", "realsense")
    device = hello.get("inventory", {}).get("device", {})
    serial_field = "mxid" if backend == "oak" else "camera_info.serial_number"
    if device.get(serial_field) != camera["serial"]:
        errors.append("Inventory serial mismatch")
    identity_parameter = {"uvc": "device_path", "oak": "mxid", "realsense": "serial_no"}[backend]
    identity = binding_id(camera)
    live_params = state.get("parameters", {})
    if state.get("serial") != camera["serial"] or live_params.get(identity_parameter) != identity:
        errors.append("ROS parameter hardware identity mismatch: " + identity_parameter)
    params = hello.get("startup", {}).get("active_config", {})
    try:
        expected_rates = acquisition_rates(camera, params)
    except (KeyError, TypeError, ValueError) as exc:
        errors.append("Invalid active acquisition profile: " + str(exc))
        expected_rates = {}
    rates = state.get("rates", {})
    for suffix, expected in expected_rates.items():
        topic = camera["namespace"] + "/" + suffix
        if suffix.endswith(("image_raw", "image_rect_raw")) and counts[topic] < 5:
            errors.append("Missing images: " + suffix)
        # Derived RealSense streams may publish at their own rate.
        if backend != "oak" and suffix not in ("color/image_raw", "depth/image_rect_raw", "gyro/sample", "accel/sample"):
            continue
        rate = rates.get(topic, {})
        if rate.get("hz", 0) < expected * .70 or rate.get("age", 999) > 2:
            errors.append(f"Low or stale rate: {suffix} ({rate.get('hz', 0):g}/{expected:g} Hz)")
    if "depth/color/points" in expected_rates and cloud.get("points", 0) < 100:
        errors.append("No usable cloud")
    if any(not f.startswith(camera["alias"] + "_") for f in frames):
        errors.append("Cross-camera frame ID")
    transforms = state.get("details", {}).get("/tf_static", {}).get("transforms", [])
    if not transforms:
        errors.append("Missing static transforms")
    for t in transforms:
        if not t["child_frame_id"].startswith(camera["alias"] + "_"):
            errors.append("Cross-camera TF")
    if backend == "oak":
        required_params = ["fps"]
        if "rgb_fps" in params:
            required_params.append("rgb_fps")
        if "imu" in expected_rates or "gyro/sample" in expected_rates or "accel/sample" in expected_rates:
            required_params.append("imu_hz")
        for name in required_params:
            if name not in params or live_params.get(name) != params[name]:
                errors.append("Missing or inconsistent OAK acquisition parameter: " + name)
    elif len(live_params) < (10 if backend == "uvc" else 30):
        errors.append("Parameter service unavailable")
    if backend == "uvc":
        rgb = images.get(camera["namespace"] + "/color/image_raw", {})
        if rgb and rgb.get("gray_p99", 255) <= 8:
            errors.append("RGB image is nearly black; check exposure and scene illumination")
        if device.get("binding") != identity:
            errors.append("UVC port mismatch")
    if backend in ("uvc", "oak"):
        statuses = state.get("details", {}).get("/diagnostics", {}).get("status", [])
        if not statuses or any(s["hardware_id"] != identity for s in statuses):
            errors.append("Missing or foreign camera diagnostics")
    return {"passed": not errors, "errors": errors, "camera": camera, "counts": dict(counts),
        "images": images, "cloud": cloud, "frames": sorted(frames), "state": state,
        "hello": hello, "ssh_stderr": transport.error}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.)
    parser.add_argument("--host", default="192.168.1.135")
    parser.add_argument("--user", default="sunrise")
    parser.add_argument("--output", default="diagnostics/realsense_multi/validation.json")
    args = parser.parse_args()
    cmd = 'bash -c \'source "$HOME/d457_driver/d457_camera/env.sh"; python3 -m realsense_multi.catalog\''
    raw = subprocess.run(ssh_args(args.host, args.user) + [cmd], capture_output=True, check=True, timeout=15)
    cameras = validate(json.loads(raw.stdout)["cameras"])
    with ThreadPoolExecutor(max_workers=len(cameras)) as executor:
        results = list(executor.map(lambda c: check(c, args.duration, args.host, args.user), cameras))
    output = {"passed": all(r["passed"] for r in results), "cameras": results}
    path = Path(args.output); path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(output, ensure_ascii=False, indent=2))
    for result in results:
        print(json.dumps({"alias": result["camera"]["alias"], "passed": result["passed"],
            "errors": result["errors"], "images": result["images"], "cloud": result["cloud"],
            "rates": {k: round(v["hz"], 1) for k,v in result["state"].get("rates", {}).items()
                if k.endswith(("image_raw", "image_rect_raw", "/sample", "/points"))},
            "parameters": len(result["state"].get("parameters", {}))}, ensure_ascii=False))
    return 0 if output["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
