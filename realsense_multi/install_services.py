"""Install per-camera systemd units. Run after discovery, with sudo available."""
from pathlib import Path
import getpass
import subprocess
from .config import ROOT, load_registry


def main():
    user = getpass.getuser()
    if user == "root":
        raise RuntimeError("Run as the SDK owner, not root (sudo is used for systemd only)")
    unit = f"""[Unit]
Description=RealSense camera %i (serial bound, independent ROS 2 instance)
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory={ROOT}
Environment=HOME={Path.home()}
Environment=ROS_DOMAIN_ID=99
ExecStart=/bin/bash {ROOT}/realsense_multi/run_camera.sh %i
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
"""
    subprocess.run(["sudo", "-n", "tee", "/etc/systemd/system/realsense-camera@.service"],
        input=unit.encode(), stdout=subprocess.DEVNULL, check=True)
    subprocess.run(["sudo", "-n", "systemctl", "daemon-reload"], check=True)
    subprocess.run(["sudo", "-n", "systemctl", "disable", "--now", "d457-camera.service"], check=True)
    for camera in load_registry():
        if camera.get("backend", "realsense") != "realsense":
            continue
        subprocess.run(["sudo", "-n", "systemctl", "enable", "--now",
            "realsense-camera@" + camera["alias"] + ".service"], check=True)


if __name__ == "__main__":
    main()
