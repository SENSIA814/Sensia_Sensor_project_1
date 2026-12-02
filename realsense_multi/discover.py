"""Register attached RealSense cameras without changing existing user settings."""
import json
import re
import yaml
import pyrealsense2 as rs
from d457_camera.probe import inventory
from .config import STATE, atomic_write, capabilities, defaults, load_registry, camera_paths, validate
from .identities import named_camera


def main():
    cameras = load_registry() if (STATE / "cameras.json").exists() else []
    known = {c["serial"]: c for c in cameras if c.get("backend", "realsense") == "realsense"}
    attached = []
    for device in rs.context().query_devices():
        serial = device.get_info(rs.camera_info.serial_number)
        info = inventory(serial)
        hardware_caps = capabilities(info)
        # The previous single-camera inventory retains streams hidden by USB2.
        previous = STATE.parent / "device_inventory.json"
        if previous.exists():
            old = json.loads(previous.read_text())
            if old.get("device", {}).get("camera_info.serial_number") == serial:
                for key, value in capabilities(old).items():
                    hardware_caps[key] |= value
        model = info["device"]["camera_info.name"]
        if serial not in known:
            model_id = re.sub(r"[^a-z0-9]", "", model.lower().split()[-1])
            alias = model_id + "_" + serial[-6:]
            if any(c["alias"] == alias for c in cameras):
                alias = model_id + "_" + serial
            camera = {"alias": alias, "serial": serial, "model": model,
                "namespace": "/camera/" + alias, "capabilities": hardware_caps}
            proposed = named_camera(camera, sdk_model=model)
            if any(c["alias"] == proposed["alias"] for c in cameras):
                # This role can already be occupied by replacement hardware.
                camera.update(mount_override=True, display_name=model + " " + serial[-6:])
                camera = named_camera(camera, sdk_model=model)
            else:
                camera = proposed
            validate(cameras + [camera])
            cameras.append(camera)
            known[serial] = camera
        camera = known[serial]
        metadata = named_camera(camera, sdk_model=model)
        # Existing aliases need an explicit migration of services and config folders.
        camera.update({k:v for k,v in metadata.items() if k not in ("alias", "namespace")})
        camera["capabilities"] = {key: value or camera["capabilities"].get(key, False)
                                   for key, value in hardware_caps.items()}
        paths = camera_paths(camera)
        atomic_write(paths["inventory"], json.dumps(info, ensure_ascii=False, indent=2))
        if not paths["config"].exists():
            atomic_write(paths["config"], yaml.safe_dump(defaults(camera), sort_keys=False))
        attached.append({**camera, "usb": info["device"].get("camera_info.usb_type_descriptor")})
    validate(cameras)
    cameras.sort(key=lambda c: (c.get("display_order", 999), c["alias"]))
    atomic_write(STATE / "cameras.json", json.dumps({"cameras": cameras}, indent=2))
    print(json.dumps({"attached": attached}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
