"""PC end-to-end control test; restores the original N300 preview setting."""
import json
from pathlib import Path
import time
import numpy as np
from s600_sensors.transport import Transport


def main():
    transport = Transport()
    state = {}
    checks = {}
    source_setting = None
    changed = False
    cloud_points = 0
    def wait(predicate, timeout=25):
        nonlocal state, cloud_points
        start = time.monotonic()
        while time.monotonic()-start < timeout:
            for header, payload in transport.poll(.05):
                state = header
                if payload:
                    points = np.frombuffer(payload, "<f4").reshape(-1,4)
                    if len(points) != header["cloud"]["count"] or not np.isfinite(points).all():
                        raise RuntimeError("Invalid cloud preview")
                    cloud_points = len(points)
                if predicate(header):
                    return header
            if transport.eof:
                raise RuntimeError("SSH bridge exited: "+transport.error)
        raise TimeoutError("No expected sensor/command response")
    def operation(command):
        request_id = time.monotonic_ns()
        transport.send(dict(command,id=request_id))
        header = wait(lambda h: any(r.get("id") == request_id for r in h.get("responses", [])))
        return next(r for r in header["responses"] if r.get("id") == request_id)
    def options(header):
        rows = header.get("n300_diagnostics", [])
        return rows[0]["values"].get("options", {}) if rows else {}
    try:
        transport.connect()
        wait(lambda h: h.get("n300_rates",{}).get("sample",{}).get("age",99)<.5 and
             h.get("mid360_rates",{}).get("points",{}).get("age",99)<.5 and bool(options(h)))
        source_setting = options(state)["preview_hz"]
        checks["both_sensors_live"] = True
        checks["mid360_status"] = operation(dict(op="service",sensor="mid360",action="status"))["ok"]
        checks["n300_logs"] = operation(dict(op="service",sensor="n300",action="logs"))["ok"]
        checks["cross_camera_control_rejected"] = not operation(dict(op="service",sensor="head_d457",action="stop"))["ok"]
        target = 25. if source_setting != 25. else 50.
        changed = True
        checks["parameter_saved_and_restart_ack"] = operation(dict(op="configure",sensor="n300",changes={"preview_hz":target}))["ok"]
        wait(lambda h: options(h).get("preview_hz") == target and h.get("n300",{}).get("ready"))
        checks["saved_parameter_effective"] = True
        checks["lidar_continues_during_n300_restart"] = state.get("mid360_rates",{}).get("points",{}).get("age",99)<.5
        checks["cloud_binary_valid"] = cloud_points > 100
    finally:
        if changed and source_setting is not None:
            restored = operation(dict(op="configure",sensor="n300",changes={"preview_hz":source_setting}))
            checks["original_parameter_restored"] = restored["ok"]
            wait(lambda h: options(h).get("preview_hz") == source_setting and h.get("n300",{}).get("ready"))
        transport.close()
    transport = Transport()
    try:
        transport.connect()
        wait(lambda h: h.get("n300_rates",{}).get("sample",{}).get("age",99)<.5 and
             h.get("mid360_rates",{}).get("points",{}).get("age",99)<.5)
        checks["reconnect_without_stopping_services"] = True
    finally:
        transport.close()
    result = dict(passed=all(checks.values()),checks=checks,source_preview_hz=source_setting,cloud_points=cloud_points,state=state)
    path = Path("diagnostics/s600_sensors/bridge_validation.json")
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!="state"},ensure_ascii=False,indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
