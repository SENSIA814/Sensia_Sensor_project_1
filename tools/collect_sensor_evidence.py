"""Collect only this task's explicit S600 reports and service/config audit."""
from datetime import datetime
import json
from pathlib import Path
import shlex
import subprocess
from zoneinfo import ZoneInfo
from d457_camera.transport import ssh_args


def main():
    target = Path(__file__).resolve().parent.parent / "diagnostics/s600_sensors"
    target.mkdir(parents=True, exist_ok=True)
    ssh = ssh_args()
    for name in ("sensor_validation_final.json", "sensor_lifecycle_validation.json",
                 "sensor_validation_processes.json", "sensor_validation_no_cameras.json",
                 "sensor_validation_multi_executor.json", "sensor_validation_split_executor.json",
                 "sensor_final_smoke.json", "sensor_source_manifest.json"):
        result = subprocess.run(ssh+["cat /home/sunrise/d457_driver/"+name],capture_output=True,text=True,check=True,timeout=15)
        json.loads(result.stdout)
        (target/name).write_text(result.stdout)
    script = '''import hashlib,json,subprocess
from pathlib import Path
root=Path('/home/sunrise/d457_driver')
units=['n300-imu.service','mid360-lidar.service']+['realsense-camera@'+x+'.service' for x in ['head_d457','chest_d430','chassis_d457']]+['uvc-camera@'+x+'.service' for x in ['left_wrist_rgb','right_wrist_rgb']]
services={u:dict(line.split('=',1) for line in subprocess.check_output(['systemctl','show',u,'-p','MainPID','-p','ActiveState','-p','SubState','-p','UnitFileState','-p','NRestarts'],text=True).splitlines() if '=' in line) for u in units}
paths=[root/'sensor_config/n300.yaml',root/'sensor_config/mid360.yaml',root/'realsense_config/cameras.json']+list((root/'realsense_config').glob('*/camera.yaml'))
configs={str(p.relative_to(root)):{'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'content':p.read_text()} for p in paths}
print(json.dumps({'services':services,'configs':configs,'lidar_route':subprocess.check_output(['ip','route','get','192.168.1.132'],text=True),'python':subprocess.check_output(['python3','--version'],text=True),'processes':subprocess.check_output(['ps','-eo','pid,args'],text=True).splitlines()},ensure_ascii=False))
'''
    result = subprocess.run(ssh+["python3 -c "+shlex.quote(script)],capture_output=True,text=True,check=True,timeout=20)
    audit = json.loads(result.stdout)
    audit["processes"] = [line for line in audit["processes"] if any(x in line for x in
        ("-m n300_imu.ros_node", "-m n300_imu.filter_node", "-m mid360_lidar.ros_node", "-m s600_sensors.camera_worker")) and "python3 -c" not in line]
    (target/"service_audit.json").write_text(json.dumps(audit,ensure_ascii=False,indent=2))
    validation = json.loads((target/"sensor_validation_final.json").read_text())
    lifecycle = json.loads((target/"sensor_lifecycle_validation.json").read_text())
    bridge = json.loads((target/"bridge_validation.json").read_text())
    summary = dict(time=datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds"),
        passed=validation["passed"] and lifecycle["passed"] and bridge["passed"],
        concurrent_seconds=validation["duration_s"],
        rates_hz={"n300_raw":validation["rates"]["n300"]["imu_raw"],
                  "n300_eskf":validation["rates"]["n300"]["imu"],
                  "mid360_points":validation["rates"]["mid360"]["points"],
                  "mid360_imu":validation["rates"]["mid360"]["imu"]},
        camera_rates_hz={k:v["hz"] for k,v in validation["cameras"].items()},
        acquisition_drops_delta=validation["n300_acquisition_counter_deltas"],
        filter_drops_delta=validation["n300_filter_counter_deltas"],
        services=audit["services"],
        limitations=["Host-aligned timestamps; no hardware time synchronization or installation extrinsic calibration",
                     "MID360 zero point CRC compatibility remains explicit and reported as WARN",
                     "Startup/historical serial CRC, loss and clock-reset counters are preserved in detailed reports",
                     "No physical power-cycle/unplug or long-duration soak test performed in this integration task"])
    (target/"summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__ == "__main__":
    main()
