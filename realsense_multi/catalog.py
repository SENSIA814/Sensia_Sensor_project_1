"""Read registered cameras without opening the USB devices."""
import json
from .config import load_registry, camera_paths


def catalog():
    result = []
    for camera in sorted(load_registry(), key=lambda c: (c.get("display_order", 999), c["alias"])):
        row = dict(camera)
        paths = camera_paths(camera)
        if paths["status"].exists():
            row["startup"] = json.loads(paths["status"].read_text())
        if paths["inventory"].exists():
            info = json.loads(paths["inventory"].read_text())["device"]
            row["usb"] = info.get("camera_info.usb_type_descriptor", "?")
        if camera.get("backend") == "oak" and row.get("startup", {}).get("usb"):
            row["usb"] = row["startup"]["usb"]
        result.append(row)
    return {"cameras": result}


if __name__ == "__main__":
    print(json.dumps(catalog(), ensure_ascii=False))
