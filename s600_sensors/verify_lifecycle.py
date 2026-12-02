"""S600 integration test: stop each added service, then restore both in finally."""
import hashlib
import json
from pathlib import Path
import subprocess
import time
from .client import SensorSuite, SensorClient
from .control import run, SERVICES
from .installation import installed_cameras
from realsense_multi.streams import active_config, acquisition_rates
from realsense_multi.config import service_unit
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo


ROOT = Path(__file__).resolve().parent.parent


def process_ids(units):
    return {u: subprocess.check_output(["systemctl", "show", u, "--property=MainPID", "--value"], text=True).strip() for u in units}


def config_hashes():
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (ROOT/"realsense_config").rglob("*") if p.is_file() and p.name in ("camera.yaml", "cameras.json")}


def main():
    registered = installed_cameras()
    aliases = [device["alias"] for device in registered]
    camera_units = [service_unit(device) for device in registered]
    profiles = [acquisition_rates(device, active_config(device)) for device in registered]
    image_keys = ["color/image_raw" if "color/image_raw" in rates else "depth/image_rect_raw" for rates in profiles]
    expected_info_hz = [rates[key] for key, rates in zip(image_keys, profiles)]
    checks, details = {}, {}
    before_pids, before_configs = process_ids(camera_units), config_hashes()
    with SensorSuite() as suite:
        camera = [SensorClient("/camera/"+a, {"info": CameraInfo}, selected=()) for a in aliases]
        for key, client in zip(image_keys, camera):
            suffix = key.split("/", 1)[0] + "/camera_info"
            client.subs.append(client.create_subscription(CameraInfo, client.namespace+"/"+suffix,
                lambda msg, c=client: c._receive("info", msg), qos_profile_sensor_data))
            suite.executor.add_node(client)
        def spin(seconds):
            start = time.monotonic()
            while time.monotonic()-start < seconds:
                suite.spin_once(.01)
        try:
            spin(4)
            # The already running services must reject a second hardware owner.
            from n300_imu.driver import Driver as N300Driver
            other = N300Driver()
            try:
                other.open()
                checks["n300_exclusive"] = False
            except OSError:
                checks["n300_exclusive"] = True
            finally:
                other.close()
            from mid360_lidar.driver import Driver as LidarDriver, Config
            other = LidarDriver(Config("192.168.1.132", "192.168.1.50", allow_zero_point_crc=True))
            try:
                other.open()
                checks["mid360_exclusive"] = False
            except OSError:
                checks["mid360_exclusive"] = True
            finally:
                other.close()
            for sensor, client, key, peer, peer_key in (
                ("n300",suite.imu,"imu_raw",suite.lidar,"points"),
                ("mid360",suite.lidar,"points",suite.imu,"imu_raw")):
                if not run(sensor, "stop")["ok"]:
                    raise RuntimeError("Could not stop "+sensor)
                spin(1)
                initial = client.sequences.get(key, 0)
                other_count = peer.sequences.get(peer_key, 0)
                camera_counts = [c.sequences.get("info", 0) for c in camera]
                spin(3)
                checks[sensor+"_stopped"] = client.sequences.get(key,0) == initial and not client.fresh(key)
                checks[sensor+"_peer_continues"] = peer.sequences.get(peer_key,0)-other_count > 15
                checks[sensor+"_all_cameras_continue"] = all(c.fresh("info", max_age=max(.5, 2.5/hz)) and c.sequences.get("info",0)-n >= 3 * hz * .50
                    for c,n,hz in zip(camera,camera_counts,expected_info_hz))
                details[sensor] = dict(peer_messages=peer.sequences.get(peer_key,0)-other_count,
                    camera_messages={a:c.sequences.get("info",0)-n for a,c,n in zip(aliases,camera,camera_counts)})
                if not run(sensor,"start")["ok"]:
                    raise RuntimeError("Could not restore "+sensor)
                spin(6)
                checks[sensor+"_recovered"] = client.fresh(key)
        finally:
            for sensor in SERVICES:
                run(sensor,"start")
            spin(3)
            for client in camera:
                suite.executor.remove_node(client)
                client.destroy_node()
    checks["camera_processes_unchanged"] = before_pids == process_ids(camera_units)
    checks["camera_configs_unchanged"] = before_configs == config_hashes()
    checks["seven_services_active_enabled"] = all(subprocess.run(["systemctl", action, "--quiet", u]).returncode == 0
        for u in [*camera_units,*SERVICES.values()] for action in ("is-active","is-enabled"))
    result = dict(passed=all(checks.values()),checks=checks,details=details,camera_pids=before_pids)
    (ROOT/"sensor_lifecycle_validation.json").write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
