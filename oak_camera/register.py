"""Replace the chassis camera and optionally move its RealSense to the head."""
import argparse
from datetime import datetime
import fcntl
import json
import shutil
import subprocess

import yaml
from realsense_multi.config import (ROOT, STATE, atomic_write, camera_paths,
                                    load_registry, service_unit, validate)
from .probe import inspect
from . import CHASSIS_ALIAS as CHASSIS

LEGACY_CHASSIS = "chassis_d457"
HEAD = "head_d457"


def plan(cameras, info, previous_serial, move_to_head):
    roles = {c["alias"]: c for c in cameras}
    if CHASSIS in roles:
        raise ValueError("Target chassis alias is already registered")
    old = roles.pop(LEGACY_CHASSIS)
    if old.get("backend", "realsense") != "realsense" or old["serial"] != previous_serial:
        raise ValueError("Current chassis binding does not match the requested RealSense serial")
    if info["model"] != "OAK-D-PRO" or set(info["cameras"]) != {"CAM_A", "CAM_B", "CAM_C"}:
        raise ValueError("Expected an EEPROM-identified OAK-D Pro with a complete stereo pair")
    imu = info["imu"] not in ("", "NONE", "UNKNOWN")
    oak = dict(alias=CHASSIS, location="chassis", backend="oak", serial=info["mxid"],
               model=info["eeprom_product"], sdk_model=info["product"],
               display_name="Chassis " + info["eeprom_product"], display_order=old["display_order"],
               namespace="/camera/" + CHASSIS, mount_override=True,
               capabilities=dict(color=True, depth=True, infra1=True, infra2=True,
                                 aligned_depth=True, pointcloud=True, combined_imu=imu, imu=imu,
                                 gyro=imu, accel=imu))
    roles[CHASSIS] = oak
    if move_to_head:
        head = roles[HEAD]
        if head.get("backend", "realsense") != "realsense":
            raise ValueError("Expected a RealSense in the existing head role")
        model = old.get("sdk_model", old["model"])
        roles[HEAD] = dict(old, alias=HEAD, namespace=head["namespace"], location="head",
                           display_order=head["display_order"], display_name="Head " + model,
                           model=model, mount_override=True)
    return validate(sorted(roles.values(), key=lambda c: c["display_order"]))


def systemctl(*args, check=True):
    return subprocess.run(["sudo", "-n", "systemctl", *args], check=check,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=60)


def wait_for_images(aliases):
    for alias in aliases:
        subprocess.run(["ros2", "topic", "echo", "/camera/" + alias + "/color/image_raw",
                        "sensor_msgs/msg/Image", "--field", "header.frame_id",
                        "--qos-reliability", "best_effort", "--once"],
                       timeout=65, check=True)


def migrate(previous, updated, info, move_to_head, frame_rates):
    old_aliases = [LEGACY_CHASSIS, HEAD] if move_to_head else [LEGACY_CHASSIS]
    new_aliases = [CHASSIS, HEAD] if move_to_head else [CHASSIS]
    old = {c["alias"]: c for c in previous}
    new = {c["alias"]: c for c in updated}
    old_units = [service_unit(old[k]) for k in old_aliases]
    new_units = [service_unit(new[k]) for k in new_aliases]
    if (STATE / CHASSIS).exists() or (STATE / CHASSIS).is_symlink():
        raise ValueError("Destination has existing configuration: " + CHASSIS)
    saved = yaml.safe_load(camera_paths(old[LEGACY_CHASSIS])["config"].read_text())
    if move_to_head and str(saved.get("serial_no")) != old[LEGACY_CHASSIS]["serial"]:
        raise ValueError("Saved camera settings do not belong to the previous chassis serial")
    backup = ROOT / "backups" / ("oak-chassis-" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    registry = STATE / "cameras.json"
    shutil.copy2(registry, backup / "cameras.json")
    for alias in old_aliases:
        shutil.copytree(STATE / alias, backup / alias)
    units = list(dict.fromkeys(old_units + new_units))
    before = {u: {flag: systemctl("is-" + flag, u, check=False).returncode == 0
                  for flag in ("active", "enabled")} for u in units}
    atomic_write(backup / "units.json", json.dumps(before, indent=2))
    print("Configuration backup:", backup, flush=True)
    try:
        systemctl("stop", *old_units)
        systemctl("disable", old_units[0])
        for alias in old_aliases:
            (STATE / alias).rename(backup / ("retired-" + alias))
        if move_to_head:
            head_paths = camera_paths(new[HEAD])
            saved.update(camera_name=HEAD, camera_namespace="camera", serial_no=new[HEAD]["serial"])
            atomic_write(head_paths["config"], yaml.safe_dump(saved, sort_keys=False))
        if info is None:
            # Same OAK, new name. Preserve its complete saved configuration,
            # including the independent RGB rate and the EEPROM inventory.
            shutil.copytree(backup / ("retired-" + LEGACY_CHASSIS), STATE / CHASSIS,
                            ignore=shutil.ignore_patterns("status.json"))
        else:
            paths = camera_paths(new[CHASSIS])
            atomic_write(paths["config"], yaml.safe_dump({"ros__parameters": frame_rates}))
            inventory = dict(info, backend="oak", device={"mxid": info["mxid"], "camera_info.name": info["eeprom_product"],
                             "camera_info.serial_number": info["mxid"], "camera_info.usb_type_descriptor": info["usb"]})
            atomic_write(paths["inventory"], json.dumps(inventory, indent=2))
        atomic_write(registry, json.dumps({"cameras": updated}, indent=2))
        if info is None:
            if before[old_units[0]]["enabled"]:
                systemctl("enable", new_units[0])
            if before[old_units[0]]["active"]:
                systemctl("start", new_units[0])
                wait_for_images(new_aliases)
        else:
            systemctl("enable", "--now", *new_units)
            wait_for_images(new_aliases)
    except BaseException:
        systemctl("stop", *new_units, check=False)
        for alias, destination in zip(old_aliases, new_aliases):
            retired = backup / ("retired-" + alias)
            if retired.exists():
                if (STATE / destination).exists():
                    (STATE / destination).rename(backup / ("failed-" + destination))
                retired.rename(STATE / alias)
        atomic_write(registry, (backup / "cameras.json").read_text())
        for u, flags in before.items():
            systemctl("enable" if flags["enabled"] else "disable", u, check=False)
            if flags["active"]:
                systemctl("start", u, check=False)
        raise
    # Reload the role table of the optional read-only source-frame monitor.
    if info is not None:
        systemctl("try-restart", "s600-camera-watchdog.service", check=False)
    print("Registered roles:", [(k, new[k]["serial"], service_unit(new[k])) for k in new_aliases])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mxid", required=True)
    parser.add_argument("--previous-serial", help="Required when replacing a RealSense")
    parser.add_argument("--move-chassis-to-head", action="store_true")
    parser.add_argument("--fps", type=int, choices=range(1, 31),
                        help="Stereo FPS. With this option alone RGB follows the same rate.")
    parser.add_argument("--rgb-fps", type=int, choices=range(1, 61), help="Independent RGB FPS")
    parser.add_argument("--apply", action="store_true", help="Switch roles after saving a backup")
    args = parser.parse_args()
    with (STATE / "oak-migration.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        previous = load_registry()
        roles = {c["alias"]: c for c in previous}
        current = roles.get(CHASSIS) or roles.get(LEGACY_CHASSIS)
        if current is None:
            raise ValueError("No registered chassis camera to migrate")
        if current.get("backend") == "oak":
            if current["serial"] != args.mxid:
                raise ValueError("Requested MXID differs from the registered OAK")
            if args.move_chassis_to_head and not any(c["alias"] == HEAD and c["serial"] == args.previous_serial for c in previous):
                raise ValueError("Chassis already bound but head binding differs")
            if current["alias"] == CHASSIS:
                print("Requested camera bindings already installed")
                return
            renamed = dict(current, alias=CHASSIS, namespace="/camera/" + CHASSIS)
            updated = validate([renamed if c["alias"] == LEGACY_CHASSIS else c for c in previous])
            print(f"{current['namespace']} -> {renamed['namespace']} (MXID {args.mxid})", flush=True)
            if args.apply:
                migrate(previous, updated, None, False, None)
            return
        if not args.previous_serial:
            parser.error("Replacing a RealSense requires --previous-serial")
        info = inspect(args.mxid)
        updated = plan(previous, info, args.previous_serial, args.move_chassis_to_head)
        print(json.dumps({"product": info["eeprom_product"], "mxid": info["mxid"],
                          "roles": [(c["alias"], c["serial"]) for c in updated]}, indent=2), flush=True)
        if args.apply:
            from .capture import requested_rates
            overrides = {k: v for k, v in (("fps", args.fps), ("rgb_fps", args.rgb_fps)) if v is not None}
            rgb, stereo = requested_rates(overrides)
            migrate(previous, updated, info, args.move_chassis_to_head, {"fps": stereo, "rgb_fps": rgb})


if __name__ == "__main__":
    main()
