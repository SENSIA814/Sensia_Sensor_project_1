"""Root-only ExecStartPre: reapply MID360 cable route using saved addresses."""
import json
from pathlib import Path
import sys
import yaml

root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(root))
from mid360_lidar.network import configure


def main():
    options = yaml.safe_load((root / "sensor_config/mid360.yaml").read_text())["mid360_driver"]["ros__parameters"]
    # Physical eth1 binding is deliberate for this S600. Change explicitly when
    # rewiring; the helper rejects wireless interfaces and conflicting routes.
    print(json.dumps(configure("eth1", options["host_ip"], options["lidar_ip"], apply=True)))


if __name__ == "__main__":
    main()
