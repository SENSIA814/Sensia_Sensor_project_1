"""One supervisor per serial; one official ROS driver process per camera."""
import argparse
import fcntl
import json
import os
import time
import yaml
from .config import ROOT,STATE, resolve, camera_paths, atomic_write, runtime_config


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("camera")
    args = parser.parse_args()
    camera = resolve(args.camera)
    if camera.get("backend", "realsense") != "realsense":
        raise ValueError("This service only owns RealSense devices: " + camera["alias"])
    paths = camera_paths(camera)
    from d457_camera.probe import inventory
    while True:
        try:
            # Serialize control-query probing; do not serialize capture processes.
            with (STATE / "probe.lock").open("w") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                info = inventory(camera["serial"])
            params, changes = runtime_config(camera, yaml.safe_load(paths["config"].read_text()), info)
            atomic_write(paths["inventory"], json.dumps(info, ensure_ascii=False, indent=2))
            atomic_write(paths["runtime"], yaml.safe_dump(params, sort_keys=False))
            from .composition import enabled
            composed,composition_error=enabled(camera)
            status = {"serial": camera["serial"], "namespace": camera["namespace"],
                "usb": info["device"].get("camera_info.usb_type_descriptor"), "fallbacks": changes,
                "started_at": time.time(), "active_config": params,
                "preview_transport":"ros2-intra-process" if composed else "dds",
                "composition_error":composition_error}
            atomic_write(paths["status"], json.dumps(status, indent=2))
            print(json.dumps(status), flush=True)
            if composed:
                os.execvp('ros2',['ros2','launch',str(ROOT/'realsense_multi/composed.launch.py'),
                    'camera:='+camera['alias'],'runtime:='+str(paths['runtime'])])
            os.execvp("ros2", ["ros2", "launch", "realsense2_camera", "rs_launch.py",
                "camera_namespace:=camera", "camera_name:=" + camera["alias"],
                "config_file:=" + str(paths["runtime"])])
        except (RuntimeError, OSError) as exc:
            print(camera["alias"] + ": waiting for serial " + camera["serial"] + ": " + str(exc), flush=True)
            time.sleep(4)


if __name__ == "__main__":
    main()
