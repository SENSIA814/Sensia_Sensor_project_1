"""Install the unified workbench shortcut and optionally launch its native UI."""
import argparse
import os
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--launch",action="store_true")
    parser.add_argument("--screenshot")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    script = root / "启动S600传感器工作台.sh"
    script.chmod(0o755)
    text = f'''[Desktop Entry]
Version=1.0
Type=Application
Name=S600 传感器工作台
Comment=五相机、N300 PRO、MID360 远程查看与调试
Exec="{script}"
Icon=camera-photo
Terminal=false
Categories=Development;Science;
StartupNotify=false
'''
    for folder, name in ((Path.home()/".local/share/applications","s600-sensor-studio.desktop"),
                         (Path.home()/"桌面","S600 传感器工作台.desktop")):
        folder.mkdir(parents=True,exist_ok=True)
        path = folder/name
        path.write_text(text)
        path.chmod(0o755)
        print(path)
    if args.launch:
        logdir = root / "diagnostics/s600_sensors"
        logdir.mkdir(parents=True,exist_ok=True)
        environment = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2")
        command = ["/usr/bin/python3","-m","realsense_multi.app"]
        if args.screenshot:
            command += ["--screenshot",args.screenshot,"--screenshot-after","20"]
        with (logdir/"desktop.log").open("ab") as stream:
            process = subprocess.Popen(command, cwd=root,
                env=environment, stdout=stream,stderr=stream,stdin=subprocess.DEVNULL,start_new_session=True)
        (logdir/"desktop.pid").write_text(str(process.pid))
        print("Started unified workbench PID",process.pid)


if __name__ == "__main__":
    main()
