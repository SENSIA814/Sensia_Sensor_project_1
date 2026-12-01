"""Explicit port migration after the operator physically moves one wrist camera."""
import argparse
from datetime import datetime
import json
import shutil
import subprocess
from realsense_multi.config import STATE, resolve, load_registry, validate, camera_paths, atomic_write, service_unit
from .device import inspect


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", required=True)
    parser.add_argument("--device", required=True)
    args = parser.parse_args()
    camera = resolve(args.camera)
    if camera.get("backend") != "uvc": raise ValueError("Only UVC port bindings can be migrated")
    updated = {**camera, "device_path": args.device}
    cameras = [updated if c["alias"]==camera["alias"] else c for c in load_registry()]
    validate(cameras)
    info = inspect(updated)
    backup = STATE.parent/"backups"/("wrist-port-"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    shutil.copy2(STATE/"cameras.json",backup/"cameras.json")
    shutil.copytree(camera_paths(camera)["config"].parent,backup/camera["alias"])
    subprocess.run(["sudo","-n","systemctl","stop",service_unit(camera)],check=True)
    atomic_write(camera_paths(updated)["inventory"], json.dumps(info,indent=2))
    camera_paths(updated)["status"].unlink(missing_ok=True)
    atomic_write(STATE/"cameras.json",json.dumps({"cameras":cameras},indent=2))
    subprocess.run(["sudo","-n","systemctl","start",service_unit(updated)],check=True)
    print(json.dumps({"camera":updated,"backup":str(backup)},indent=2))


if __name__ == "__main__": main()
