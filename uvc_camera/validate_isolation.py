"""On S600: real control persistence, restart recovery and cross-camera isolation."""
import hashlib
import json
from pathlib import Path
import subprocess
import time
import yaml
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from realsense_multi.client import CameraClient
from realsense_multi.config import load_registry, camera_paths, atomic_write, service_unit


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    clients = {c["alias"]:CameraClient(c["alias"]) for c in load_registry()}
    for c in clients.values(): executor.add_node(c)
    left, right = clients["left_wrist_rgb"], clients["right_wrist_rgb"]
    parameters = AsyncParameterClient(left,left.camera["namespace"])
    path = camera_paths(left.camera)["config"]
    original = path.read_text()
    original_config = yaml.safe_load(original)
    original_value = original_config["brightness"]
    changed = original_value+1 if original_value<255 else original_value-1
    others = {k:camera_paths(c.camera)["config"] for k,c in clients.items() if c is not left}
    hashes = {k:hashlib.sha256(p.read_bytes()).hexdigest() for k,p in others.items()}
    report = {"checks":{},"errors":[]}

    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end: executor.spin_once(timeout_sec=.02)

    def wait(future):
        deadline=time.monotonic()+10
        while not future.done() and time.monotonic()<deadline: executor.spin_once(timeout_sec=.02)
        if not future.done(): raise TimeoutError("Parameter service timeout")
        return future.result()

    def set_parameter(name,value,expected=True):
        results=wait(parameters.set_parameters([Parameter(name,value=value)])).results
        if all(r.successful for r in results)!=expected:
            raise RuntimeError(f"Unexpected result for {name}: {results}")

    def counts():
        return {k:sum(n for topic,n in c.sequences.items() if topic.endswith(("image_raw","image_rect_raw")))
                for k,c in clients.items()}

    def service(action):
        subprocess.run(["sudo","-n","systemctl",action,service_unit(left.camera)],check=True,timeout=25)

    try:
        spin(5)
        set_parameter("device_path",right.camera["device_path"],expected=False)
        set_parameter("auto_exposure",2,expected=False)
        set_parameter("color_profile","640,480,30",expected=False)
        report["checks"]["invalid_identity_menu_profile_rejected"]=True
        set_parameter("brightness",changed)
        config={**original_config,"brightness":changed}
        atomic_write(path,yaml.safe_dump(config,sort_keys=False))
        service("restart")
        spin(8)
        actual=parameter_value_to_python(wait(parameters.get_parameters(["brightness"])).values[0])
        if actual!=changed: raise AssertionError("Saved brightness did not survive restart")
        report["checks"]["parameter_persisted_after_restart"]=actual
        service("stop")
        spin(2)
        before=counts()
        spin(5)
        after=counts()
        deltas={k:after[k]-before[k] for k in before}
        report["checks"]["frames_during_left_stopped"]=deltas
        if deltas["left_wrist_rgb"]: raise AssertionError("Stopped camera still publishing")
        if any(v<5 for k,v in deltas.items() if k!="left_wrist_rgb"):
            raise AssertionError("Another camera did not continue during independent stop")
        if any(hashlib.sha256(p.read_bytes()).hexdigest()!=hashes[k] for k,p in others.items()):
            raise AssertionError("Another camera configuration changed")
        report["checks"]["other_startup_configs_unchanged"]=True
    except Exception as exc:
        report["errors"].append(repr(exc))
    finally:
        atomic_write(path,original)
        service("restart")
        spin(8)
        report["restored_brightness"]=parameter_value_to_python(wait(parameters.get_parameters(["brightness"])).values[0])
        report["passed"]=not report["errors"] and report["restored_brightness"]==original_value
        Path("wrist_isolation_validation.json").write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))
        for c in clients.values():c.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
    return 0 if report["passed"] else 1


if __name__ == "__main__":raise SystemExit(main())
