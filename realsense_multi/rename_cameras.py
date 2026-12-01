"""Migrate role-based names without losing saved camera settings. Run on S600."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import subprocess
import yaml
from .config import ROOT, STATE, load_registry, validate, camera_paths, atomic_write
from .identities import named_camera


def systemctl(*args, check=True):
    return subprocess.run(["sudo", "-n", "systemctl", *args], check=check,
        capture_output=True, text=True, timeout=60)


def unit(camera):
    return "realsense-camera@" + camera["alias"] + ".service"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    previous = load_registry()
    updated = [named_camera(c) for c in previous]
    validate(updated)
    changes = [(old, new) for old, new in zip(previous, updated) if old["alias"] != new["alias"]]
    updated.sort(key=lambda c: (c.get("display_order", 999), c["alias"]))
    plan = [{"serial": old["serial"], "from": old["alias"], "to": new["alias"],
             "namespace": new["namespace"]} for old, new in changes]
    print(json.dumps({"changes": plan, "apply": args.apply}, indent=2), flush=True)
    for old, new in changes:
        if camera_paths(new)["config"].parent.exists():
            raise RuntimeError("Destination already exists: " + new["alias"])
        cfg = yaml.safe_load(camera_paths(old)["config"].read_text())
        if str(cfg.get("serial_no")) != old["serial"]:
            raise RuntimeError("Saved serial mismatch: " + old["alias"])
    if not args.apply:
        return
    if not changes:
        atomic_write(STATE / "cameras.json", json.dumps({"cameras": updated}, indent=2))
        print("Names already applied; metadata refreshed.")
        return
    backup = ROOT / "backups" / ("camera-names-" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    shutil.copytree(STATE, backup / "state")
    old_registry = (STATE / "cameras.json").read_text()
    active = {old["alias"]: systemctl("is-active", unit(old), check=False).returncode == 0 for old, _ in changes}
    enabled = {old["alias"]: systemctl("is-enabled", unit(old), check=False).returncode == 0 for old, _ in changes}
    atomic_write(backup / "migration.json", json.dumps({"plan": plan, "active": active, "enabled": enabled}, indent=2))
    created = []
    try:
        # Prepare complete new configurations before interrupting any streams.
        for old, new in changes:
            source, target = camera_paths(old), camera_paths(new)
            shutil.copytree(source["config"].parent, target["config"].parent)
            created.append(target["config"].parent)
            config = yaml.safe_load(target["config"].read_text())
            config.update(camera_name=new["alias"], camera_namespace="camera", serial_no=new["serial"], tf_prefix="")
            atomic_write(target["config"], yaml.safe_dump(config, sort_keys=False))
            # These files describe a previous run; the new service regenerates them.
            target["status"].unlink(missing_ok=True)
            target["runtime"].unlink(missing_ok=True)
        systemctl("disable", "--now", *[unit(old) for old, _ in changes])
        atomic_write(STATE / "cameras.json", json.dumps({"cameras": updated}, indent=2))
        systemctl("enable", "--now", *[unit(new) for _, new in changes])
        for old, _ in changes:
            camera_paths(old)["config"].parent.rename(backup / ("retired-" + old["alias"]))
    except Exception:
        systemctl("disable", "--now", *[unit(new) for _, new in changes], check=False)
        atomic_write(STATE / "cameras.json", old_registry)
        for old, _ in changes:
            original = camera_paths(old)["config"].parent
            retired = backup / ("retired-" + old["alias"])
            if not original.exists() and retired.exists():
                retired.rename(original)
        for path in created:
            if path.exists(): path.rename(backup / ("failed-" + path.name))
        for old, _ in changes:
            if enabled[old["alias"]]: systemctl("enable", unit(old), check=False)
            if active[old["alias"]]: systemctl("start", unit(old), check=False)
        raise
    print(json.dumps({"backup": str(backup), "cameras": updated}, indent=2), flush=True)


if __name__ == "__main__":
    main()
