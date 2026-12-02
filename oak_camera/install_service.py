"""Install the OAK systemd template. Registration starts a selected instance."""
import getpass
from pathlib import Path
import subprocess

from realsense_multi.config import ROOT


def main():
    user = getpass.getuser()
    if user == "root":
        raise RuntimeError("Run as the account that owns the camera SDK")
    content = f"""[Unit]
Description=DepthAI OAK camera %i
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory={ROOT}
Environment=HOME={Path.home()}
Environment=ROS_DOMAIN_ID=99
Environment=OPENBLAS_NUM_THREADS=1
Environment=OMP_NUM_THREADS=1
ExecStart=/bin/bash {ROOT}/oak_camera/run_camera.sh %i
Restart=on-failure
RestartSec=4
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
"""
    subprocess.run(["sudo", "-n", "tee", "/etc/systemd/system/oak-camera@.service"],
                   input=content, text=True, stdout=subprocess.DEVNULL, check=True)
    subprocess.run(["sudo", "-n", "install", "-m", "0644", ROOT / "oak_camera/80-s600-oak.rules",
                    "/etc/udev/rules.d/80-s600-oak.rules"], check=True)
    subprocess.run(["sudo", "-n", "udevadm", "control", "--reload-rules"], check=True)
    for product in ("2485", "f63b"):
        subprocess.run(["sudo", "-n", "udevadm", "trigger", "--action=change", "--subsystem-match=usb",
                        "--attr-match=idVendor=03e7", "--attr-match=idProduct=" + product], check=True)
    subprocess.run(["sudo", "-n", "udevadm", "settle"], check=True)
    subprocess.run(["sudo", "-n", "systemctl", "daemon-reload"], check=True)


if __name__ == "__main__":
    main()
