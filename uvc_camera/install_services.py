"""Install and enable independent RGB camera services without touching Intel units."""
import getpass
from pathlib import Path
import subprocess
from realsense_multi.config import ROOT, load_registry, service_unit


def main():
    user = getpass.getuser()
    if user == "root": raise RuntimeError("Run as the SDK owner")
    unit = f"""[Unit]
Description=S600 wrist RGB camera %i (physical USB port bound)
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory={ROOT}
Environment=HOME={Path.home()}
ExecStart=/bin/bash {ROOT}/uvc_camera/run_camera.sh %i
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
"""
    subprocess.run(["sudo","-n","tee","/etc/systemd/system/uvc-camera@.service"],
        input=unit.encode(), stdout=subprocess.DEVNULL, check=True)
    subprocess.run(["sudo","-n","systemctl","daemon-reload"], check=True)
    for camera in load_registry():
        if camera.get("backend") == "uvc":
            subprocess.run(["sudo","-n","systemctl","enable","--now",service_unit(camera)], check=True)


if __name__ == "__main__": main()
