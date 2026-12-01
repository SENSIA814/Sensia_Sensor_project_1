"""Explicitly register a wrist camera by verified physical USB port."""
import argparse
from datetime import datetime
import json
import shutil
import yaml
from realsense_multi.config import STATE, validate, load_registry, atomic_write, camera_paths
from .device import inspect


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--alias", required=True)
    parser.add_argument("--device", required=True)
    parser.add_argument("--display-name", required=True)
    parser.add_argument("--order", type=int, required=True)
    args = parser.parse_args()
    camera = {"alias": args.alias, "namespace": "/camera/" + args.alias,
        "backend": "uvc", "usb_id": "0c45:64ab", "device_path": args.device,
        "serial": "", "display_name": args.display_name, "model": "DECXIN Wrist RGB",
        "display_order": args.order, "location": args.alias.removesuffix("_rgb"),
        "capabilities": {k: k=="color" for k in ("color","depth","infra1","infra2","gyro","accel")}}
    info = inspect(camera)
    camera["serial"] = info["device"]["camera_info.serial_number"]
    cameras = load_registry()
    old = next((c for c in cameras if c["alias"] == args.alias), None)
    if old and (old.get("backend") != "uvc" or old["device_path"] != args.device):
        raise ValueError("Refusing to rebind an existing camera alias")
    updated = [c for c in cameras if c["alias"] != args.alias] + [camera]
    validate(updated)
    backup = STATE.parent / "backups" / ("wrist-register-" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    shutil.copy2(STATE / "cameras.json", backup / "cameras.json")
    paths = camera_paths(camera)
    atomic_write(paths["inventory"], json.dumps(info, indent=2))
    if not paths["config"].exists():
        values = {"color_profile": "1280,720,60"}
        values.update({k: bool(v["value"]) if v["type"]=="bool" else v["value"]
                       for k,v in info["controls"].items() if not v["read_only"]})
        # Request fixed cadence. Some firmware still slows down in automatic exposure.
        values["exposure_dynamic_framerate"] = False
        # Both DECXIN wrist devices showed unusable auto-exposure behaviour at 60 FPS:
        # left emitted black frames, right slowed to ~8 FPS. Start with a tested 10 ms.
        values["auto_exposure"] = 1
        values["exposure_time_absolute"] = 100
        atomic_write(paths["config"], yaml.safe_dump(values, sort_keys=False))
    atomic_write(STATE / "cameras.json", json.dumps({"cameras": sorted(updated,
        key=lambda c: (c.get("display_order",999), c["alias"]))}, indent=2))
    print(json.dumps(camera, indent=2))


if __name__ == "__main__": main()
