"""Add a cable-only /32 address and lidar host route without changing Wi-Fi.

Run with sudo on S600 after read-only probe identifies the cable and lidar.
Changes are runtime-only. Existing conflicting host routes are not overwritten.
"""
import argparse
import ipaddress
import json
from pathlib import Path
import subprocess


def configure(interface, host_ip, lidar_ip, apply=False):
    for value in (host_ip, lidar_ip):
        address = ipaddress.IPv4Address(value)
        if address.is_multicast or address.is_unspecified or address.is_loopback:
            raise ValueError("Expected unicast LAN IPv4")
    if host_ip == lidar_ip:
        raise ValueError("Host and lidar IP must differ")
    root = Path("/sys/class/net")/interface
    if not root.exists() or (root/"wireless").exists() or interface == "lo":
        raise ValueError("Select the wired lidar interface")
    addresses = json.loads(subprocess.check_output(["ip", "-j", "address"], text=True))
    for item in addresses:
        if item["ifname"] != interface and any(a.get("local") == host_ip for a in item["addr_info"]):
            raise ValueError("Host address is already assigned to another interface")
    current = next(item for item in addresses if item["ifname"] == interface)
    routes = json.loads(subprocess.check_output(["ip", "-j", "route", "show", "exact", lidar_ip+"/32"], text=True))
    if routes and any(r.get("dev") != interface or r.get("prefsrc") != host_ip for r in routes):
        raise ValueError("Conflicting lidar host route exists; inspect it before changing")
    commands = []
    if "UP" not in current["flags"]:
        commands.append(["ip", "link", "set", "dev", interface, "up"])
    if not any(a.get("local") == host_ip for a in current["addr_info"]):
        commands.append(["ip", "address", "add", host_ip+"/32", "dev", interface])
    if not routes:
        commands.append(["ip", "route", "add", lidar_ip+"/32", "dev", interface, "src", host_ip])
    if apply:
        for command in commands:
            subprocess.run(command, check=True)
    return dict(applied=apply, interface=interface, commands=commands,
                note="Runtime only; original addresses/default route are preserved")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--interface", default="eth1")
    p.add_argument("--host-ip", default="192.168.1.50")
    p.add_argument("--lidar-ip", default="192.168.1.132")
    p.add_argument("--apply", action="store_true")
    args = p.parse_args()
    print(json.dumps(configure(args.interface, args.host_ip, args.lidar_ip, args.apply), indent=2))


if __name__ == "__main__":
    main()
