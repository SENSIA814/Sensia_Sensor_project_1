"""Install only N300/MID360 services; preserve all existing camera settings."""
from datetime import datetime
import getpass
from pathlib import Path
import shutil
import subprocess
from .control import SERVICES


def main():
    root = Path(__file__).resolve().parent.parent
    user = getpass.getuser()
    if user == "root":
        raise RuntimeError("Run as the S600 user; sudo is used only for unit installation")
    config = root / "sensor_config"
    config.mkdir(exist_ok=True)
    for sensor, package in (("n300", "n300_imu"), ("mid360", "mid360_lidar")):
        target = config / (sensor+".yaml")
        if not target.exists():
            shutil.copyfile(root / package / "config" / target.name, target)
    backup = root / "backups" / ("sensor-services-"+datetime.now().strftime("%Y%m%d_%H%M%S"))
    backup.mkdir(parents=True)
    # Read addresses from the same saved YAML as the driver, and retain the
    # existing cable-only helper's conflict checks. Never replace default route.
    network = f"ExecStartPre=+/usr/bin/python3 {root}/s600_sensors/network_setup.py\n"
    for sensor, unit in SERVICES.items():
        existing = Path("/etc/systemd/system") / unit
        if existing.exists():
            shutil.copyfile(existing, backup / unit)
        text = f"""[Unit]
Description=S600 {sensor} independent Python ROS2 acquisition
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0

[Service]
Nice=-5
Type=simple
User={user}
WorkingDirectory={root}
Environment=HOME={Path.home()}
Environment=ROS_DOMAIN_ID=99
Environment=OPENBLAS_NUM_THREADS=1
{network if sensor == 'mid360' else ''}ExecStart=/bin/bash {root}/s600_sensors/run_sensor.sh {sensor}
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
"""
        subprocess.run(["sudo", "-n", "tee", str(existing)], input=text, text=True,
                       stdout=subprocess.DEVNULL, check=True)
    subprocess.run(["sudo", "-n", "systemctl", "daemon-reload"], check=True)
    for unit in SERVICES.values():
        subprocess.run(["sudo", "-n", "systemctl", "enable", "--now", unit], check=True)
    print("Installed independent N300/MID360 services; camera services and profiles preserved.")


if __name__ == "__main__":
    main()
