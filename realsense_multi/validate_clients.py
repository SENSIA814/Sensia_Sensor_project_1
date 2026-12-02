"""Run on S600: verify concurrent Python clients and sensor/TF isolation."""
import json
from pathlib import Path
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from .client import CameraClient
from .config import binding_id, load_registry
from .streams import acquisition_rates, active_config


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    clients = [CameraClient(c["alias"]) for c in load_registry()]
    for client in clients:
        executor.add_node(client)
    started = time.monotonic()
    try:
        while time.monotonic() - started < 15.:
            executor.spin_once(timeout_sec=.02)
        result = {}
        for client in clients:
            alias = client.camera["alias"]
            errors, images = [], {}
            for suffix, msg in client.latest.items():
                if hasattr(msg, "header") and msg.header.frame_id and not msg.header.frame_id.startswith(alias + "_"):
                    errors.append("Foreign frame: " + msg.header.frame_id)
                if hasattr(msg, "encoding"):
                    a = client.image(suffix)
                    images[suffix] = {"shape": list(a.shape), "dtype": str(a.dtype)}
            points = client.points() if "depth/color/points" in client.latest else None
            expected = acquisition_rates(client.camera, active_config(client.camera))
            if "depth/color/points" in expected and (points is None or not len(points)):
                errors.append("No point cloud")
            if "color/image_raw" in expected and "color/image_raw" not in images:
                errors.append("No RGB image")
            if client.camera.get("backend") == "oak":
                for topic in expected:
                    if not client.fresh(topic, max_age=2):
                        errors.append("Missing or stale OAK stream: " + topic)
                    if topic.endswith(("image_raw", "image_rect_raw")):
                        info_key = topic.rsplit("/", 1)[0] + "/camera_info"
                        info = client.latest.get(info_key)
                        msg = client.latest.get(topic)
                        if (not info or not msg or info.width != msg.width or info.height != msg.height
                                or info.header.frame_id != msg.header.frame_id):
                            errors.append("Missing or inconsistent camera calibration: " + info_key)
            transforms = client.latest.get("tf_static")
            if not transforms: errors.append("No TF")
            else:
                for t in transforms.transforms:
                    if not t.child_frame_id.startswith(alias + "_"): errors.append("Foreign TF")
            if "diagnostics" not in client.latest: errors.append("No diagnostics")
            if client.camera.get("backend") in ("uvc", "oak") and "diagnostics" in client.latest:
                if any(s.hardware_id != binding_id(client.camera) for s in client.latest["diagnostics"].status):
                    errors.append("Foreign camera diagnostics")
            result[alias] = {"passed": not errors, "errors": errors, "serial": client.camera["serial"],
                "node": client.get_name(), "images": images, "points_shape": list(points.shape) if points is not None else [0,6],
                "sequences": client.sequences, "transforms": len(transforms.transforms) if transforms else 0}
        Path("multi_python_validation.json").write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
        return 0 if all(r["passed"] for r in result.values()) else 1
    finally:
        for client in clients: client.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
