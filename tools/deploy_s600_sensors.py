"""Deploy source and verify SHA256; never overwrite saved board configuration."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import shlex
import subprocess
import tarfile
from d457_camera.transport import ssh_args


def bundle(root):
    archive, hashes = io.BytesIO(), {}
    with tarfile.open(fileobj=archive, mode="w:gz") as tar:
        def add(path):
            name = str(path.relative_to(root))
            data = path.read_bytes()
            hashes[name] = hashlib.sha256(data).hexdigest()
            tar.add(path, arcname=name)
        for package in ("d457_camera", "realsense_multi", "uvc_camera", "oak_camera", "n300_imu", "mid360_lidar", "s600_sensors"):
            for path in sorted((root/package).rglob("*")):
                if not path.is_file() or any(x in path.parts for x in ("__pycache__", "build", "dist")) or path.suffix == ".pyc":
                    continue
                if path == root/"d457_camera/camera.yaml":
                    continue
                add(path)
        for name in ("启动S600传感器工作台.sh", "启动RealSense多相机工作台.sh",
                     "tools/deploy_s600_sensors.py", "tools/install_sensor_desktop.py",
                     "tools/verify_s600_sensor_gui.py", "tools/verify_sensor_bridge.py",
                     "tools/collect_sensor_evidence.py",
                     "tools/profile_s600_resources.py", "tools/benchmark_preview_encoder.py",
                     "tools/verify_preview_acceleration.py", "tests/test_preview_acceleration.py",
                     "tools/stress_s600_gui.py", "tools/diagnose_camera_gaps.py",
                     "tools/benchmark_local_dds.py",
                     "tools/verify_preview_reconnect.py", "tools/check_sensor_stress.py",
                     "tools/benchmark_n300_eskf.py", "tests/test_n300_native.py",
                     "tools/verify_native_receiver.py", "tests/test_sensor_optimization.py", "tests/test_d457_wire.py",
                     "tools/verify_preview_composition.py", "tests/test_pc_cloud.py",
                     "tools/verify_vpu_preview.py",
                     "tools/verify_live_composition.py",
                     "tests/test_sensor_continuity.py", "tests/test_preview_reconnect.py",
                     "tests/test_camera_watchdog.py",
                     "tests/test_s600_sensors.py", "tests/test_mid360.py", "tests/test_n300_imu.py", "tests/test_n300_stream.py",
                     "tests/test_n300_performance_equivalence.py", "tests/fixtures/n300_eskf_before_performance.py",
                     "tests/test_realsense_multi.py", "tests/test_uvc_camera.py", "tests/test_oak_registration.py",
                     "tests/test_oak_preview.py", "tests/test_oak_geometry.py", "tests/fixtures/mid360_packets.json"):
            add(root/name)
        content = json.dumps(hashes, indent=2).encode()
        info = tarfile.TarInfo("sensor_source_manifest.json")
        info.size = len(content)
        tar.addfile(info, io.BytesIO(content))
    return archive.getvalue(), hashes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.135")
    parser.add_argument("--user", default="sunrise")
    parser.add_argument("--install", action="store_true", help="Install and enable independent N300/MID360 services")
    parser.add_argument("--build-preview", action="store_true", help="Build the isolated JPU helper using the installed S600 SDK")
    parser.add_argument("--build-eskf", action="store_true", help="Build equivalent fixed-size Eigen ESKF kernel; acquisition keeps running")
    parser.add_argument("--build-receiver", action="store_true", help="Build subscription-only C++ preview receiver")
    parser.add_argument("--build-video", action="store_true", help="Build isolated VPU preview encoder")
    parser.add_argument("--tune-dds", action="store_true", help="Allow the bounded local camera DDS receive buffer, with backup")
    parser.add_argument("--protect-acquisition", action="store_true", help="Prefer IMU/lidar scheduling without restarting capture")
    parser.add_argument("--camera-watchdog", action="store_true", help="Install source-frame recovery monitor; healthy capture is left running")
    parser.add_argument("--prevent-sleep", action="store_true", help="Disable systemd sleep modes for continuous acquisition, with backup")
    parser.add_argument("--archive", help="Build a portable source archive locally, without connecting")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    archive, hashes = bundle(root)
    if args.archive:
        path = Path(args.archive)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(archive)
        print(json.dumps(dict(archive=str(path), files=len(hashes), sha256=hashlib.sha256(archive).hexdigest())))
        return
    ssh = ssh_args(args.host, args.user)
    # Existing source is backed up before extraction, including camera code.
    prepare = 'mkdir -p "$HOME/d457_driver/backups" && cd "$HOME/d457_driver" && python3 -c '+shlex.quote(
        "from pathlib import Path; import tarfile,time; "
        "p=Path('backups')/('before-sensors-'+time.strftime('%Y%m%d_%H%M%S')+'.tar.gz'); "
        "t=tarfile.open(p,'w:gz'); "
        "[t.add(n) for n in ('d457_camera','realsense_multi','uvc_camera','oak_camera','n300_imu','mid360_lidar','s600_sensors') if Path(n).exists()]; t.close()")
    subprocess.run(ssh+[prepare], check=True, timeout=60)
    subprocess.run(ssh+['tar -xzf - -C "$HOME/d457_driver"'], input=archive, check=True, timeout=60)
    verify = "from pathlib import Path; import json,hashlib; " \
        "m=json.loads(Path('sensor_source_manifest.json').read_text()); " \
        "bad=[p for p,h in m.items() if hashlib.sha256(Path(p).read_bytes()).hexdigest()!=h]; " \
        "print(json.dumps({'files':len(m),'mismatches':bad})); assert not bad"
    result = subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -c '+shlex.quote(verify)],
                            capture_output=True, text=True, check=True, timeout=30)
    print(result.stdout.strip())
    # Provide one sensor-wide entry path without moving active SDKs and units.
    project_link = """from pathlib import Path
target = Path.home() / "d457_driver"
link = Path.home() / "s600_sensors"
try:
    link.symlink_to(target, target_is_directory=True)
except FileExistsError:
    if link.resolve() != target.resolve():
        raise RuntimeError(f"{link} already refers to a different project")
"""
    subprocess.run(ssh+['python3 -c '+shlex.quote(project_link)], check=True, timeout=15)
    if args.build_preview:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && bash d457_camera/native/build.sh'], check=True, timeout=60)
    if args.build_eskf:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && bash n300_imu/native/build.sh'], check=True, timeout=60)
    if args.build_receiver:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && bash d457_camera/native/build_receiver.sh'], check=True, timeout=180)
    if args.build_video:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && bash d457_camera/native/build_video.sh'], check=True, timeout=60)
    if args.tune_dds:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -m s600_sensors.tune_dds'], check=True, timeout=30)
    if args.protect_acquisition:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -m s600_sensors.protect_acquisition'], check=True, timeout=30)
    if args.camera_watchdog:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -m s600_sensors.camera_watchdog --install'], check=True, timeout=30)
    if args.prevent_sleep:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -m s600_sensors.prevent_sleep'], check=True, timeout=60)
    if args.install:
        subprocess.run(ssh+['cd "$HOME/d457_driver" && python3 -m s600_sensors.install_services'], check=True, timeout=60)


if __name__ == "__main__":
    main()
