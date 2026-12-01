"""Read-only S600 network inventory and MID-360 broadcast discovery."""
import argparse
import json
from pathlib import Path
import subprocess

from .driver import discover


def inventory():
    addresses = json.loads(subprocess.check_output(["ip", "-j", "address"], text=True))
    for item in addresses:
        p = Path("/sys/class/net")/item["ifname"]
        item["wireless"] = (p/"wireless").exists()
        try:
            item["carrier"] = (p/"carrier").read_text().strip()
        except OSError:
            item["carrier"] = None
    return addresses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface")
    parser.add_argument("--timeout", type=float, default=2.)
    args = parser.parse_args()
    interfaces = inventory()
    result = dict(interfaces=interfaces, routes=json.loads(subprocess.check_output(
        ["ip", "-j", "route"], text=True)), devices=[], errors=[])
    names = [args.interface] if args.interface else [i["ifname"] for i in interfaces
             if i["link_type"] == "ether" and not i["wireless"] and i["carrier"] == "1"]
    for name in names:
        try:
            result["devices"].extend(discover(name, args.timeout))
        except OSError as exc:
            result["errors"].append(dict(interface=name, error=str(exc)))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
