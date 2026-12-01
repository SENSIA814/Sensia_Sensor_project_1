"""Narrow service controls shared by CLI and SSH bridge; no shell execution."""
import subprocess

SERVICES = {"n300": "n300-imu.service", "mid360": "mid360-lidar.service"}


def command(sensor, action):
    if sensor not in SERVICES:
        raise ValueError("Unknown sensor; only n300 or mid360 allowed")
    unit = SERVICES[sensor]
    if action in ("start", "stop", "restart"):
        return ["sudo", "-n", "systemctl", action, unit]
    if action == "status":
        return ["systemctl", "show", unit, "-p", "ActiveState", "-p", "SubState", "-p", "MainPID", "-p", "UnitFileState", "-p", "NRestarts"]
    if action == "logs":
        return ["journalctl", "-u", unit, "-n", "40", "--no-pager", "-o", "short-iso"]
    raise ValueError("Unknown action")


def run(sensor, action):
    result = subprocess.run(command(sensor, action), capture_output=True, text=True, timeout=30)
    return dict(sensor=sensor, action=action, ok=result.returncode == 0,
                message=(result.stdout+result.stderr)[-16000:] or ("完成" if result.returncode == 0 else "操作失败"))
