"""Validate and persist a small set of independent acquisition settings."""
from datetime import datetime
import fcntl
import math
import os
from pathlib import Path
import tempfile
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCHEMA = {"n300": {"preview_hz": (float, 1., 100.)},
          "mid360": {"publish_hz": (float, .5, 50.), "drop_zero_points": (bool, None, None)}}


def validate(sensor, changes):
    if sensor not in SCHEMA or not isinstance(changes, dict) or not changes:
        raise ValueError("Invalid sensor or empty parameter changes")
    result = {}
    for key, value in changes.items():
        if key not in SCHEMA[sensor]:
            raise ValueError("Parameter is not remotely editable: "+key)
        kind, low, high = SCHEMA[sensor][key]
        if kind is bool:
            if not isinstance(value, bool):
                raise ValueError("Expected boolean: "+key)
        else:
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("Expected number: "+key)
            value = float(value)
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{key} must be in {low}..{high}")
        result[key] = value
    return result


def save(sensor, changes, root=ROOT):
    changes = validate(sensor, changes)
    path = root / "sensor_config" / (sensor+".yaml")
    with path.with_suffix(".lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        original = path.read_text()
        config = yaml.safe_load(original)
        config[sensor+"_driver"]["ros__parameters"].update(changes)
        backup = path.with_name(path.name+"."+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".bak")
        backup.write_text(original)
        fd, name = tempfile.mkstemp(prefix=path.name+".", dir=path.parent)
        try:
            with os.fdopen(fd, "w") as stream:
                yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(name, path)
        finally:
            if os.path.exists(name):
                os.unlink(name)
    return changes
