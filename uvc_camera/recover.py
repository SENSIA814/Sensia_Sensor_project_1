"""Reset exactly one registered UVC USB device and restore its capture service."""
import argparse
import json
from pathlib import Path
import subprocess
from realsense_multi.config import resolve, service_unit


def usb_address(camera):
    if camera.get("backend") != "uvc": raise ValueError("USB recovery is limited to UVC cameras")
    device = Path(camera["device_path"]).resolve(strict=True)
    node = (Path("/sys/class/video4linux") / device.name / "device").resolve(strict=True)
    for parent in (node, *node.parents):
        if (parent / "idVendor").exists():
            actual = (parent/"idVendor").read_text().strip() + ":" + (parent/"idProduct").read_text().strip()
            if actual != camera["usb_id"]: raise ValueError("Bound USB device identity changed")
            if (parent/"bDeviceClass").read_text().strip() == "09": raise ValueError("Refusing to reset a USB hub")
            return f'{int((parent/"busnum").read_text()):03}/{int((parent/"devnum").read_text()):03}'
    raise ValueError("Bound capture device has no USB parent")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", required=True)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    camera = resolve(args.camera)
    address = usb_address(camera)
    print(json.dumps({"camera":camera["alias"], "usb_device":address,
        "binding":camera["device_path"], "dry_run":args.dry_run}),flush=True)
    if args.dry_run: return
    unit = service_unit(camera)
    subprocess.run(["sudo","-n","systemctl","stop",unit],check=True,timeout=25)
    try:
        # Re-resolve after stopping: never target a former /dev/video number or VID:PID pair.
        address = usb_address(camera)
        subprocess.run(["sudo","-n","usbreset",address],check=True,timeout=12)
    finally:
        subprocess.run(["sudo","-n","systemctl","start",unit],check=True,timeout=25)


if __name__ == "__main__": main()
