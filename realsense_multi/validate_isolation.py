"""Live integration check: guarded commands, one-camera stop and saved parameters."""
import json
from pathlib import Path
import subprocess
import threading
import time
from d457_camera.transport import Transport, ssh_args
from d457_camera.wire import unpack_zlib


def main():
    aliases = ("chest_d430", "chassis_oak_d_pro", "head_d457")
    transports = {a: Transport(camera=a, preview_fps=4, cloud_points=1000) for a in aliases}
    states, errors, output = {}, [], {}
    stop = threading.Event()
    def read(alias, transport):
        try:
            transport.connect()
            while not stop.is_set() and not transport.eof:
                for header, payload in transport.poll(.05):
                    if header["type"] == "state": states[alias] = json.loads(unpack_zlib(payload))
        except Exception as exc: errors.append(alias + ": " + repr(exc))
        finally: transport.close()
    threads = [threading.Thread(target=read, args=(a,t)) for a,t in transports.items()]
    for thread in threads: thread.start()
    def wait(predicate, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate(): return
            if errors: raise RuntimeError(errors)
            stop.wait(.1)
        raise TimeoutError("Live isolation validation timed out")
    def params(): return {a: states.get(a, {}).get("parameters", {}).get("diagnostics_period") for a in aliases}
    def counts():
        return {a: states.get(a, {}).get("rates", {}).get("/camera/"+a+"/depth/image_rect_raw", {}).get("count",0) for a in aliases}
    def service(alias, action):
        subprocess.run(ssh_args()+["sudo -n systemctl "+action+" realsense-camera@"+alias+".service"],
            check=True, capture_output=True, timeout=25)
    target = aliases[2]
    original = None
    stopped = False
    try:
        wait(lambda: len(states)==3 and params()[target] is not None and all(counts().values()))
        peer_params = {a: v for a, v in params().items() if a != target}
        original = params()[target]
        transports[target].send({"op":"set", "camera":aliases[0], "name":"diagnostics_period", "value":3.0, "persist":True})
        wait(lambda: any("拒绝跨相机" in r.get("message","") for r in states[target].get("responses",[])))
        assert params()[target] == original
        output["wrong_camera_command_rejected"] = True
        transports[target].send({"op":"set", "camera":target, "name":"diagnostics_period", "value":2.0, "persist":True})
        wait(lambda: params()[target] == 2.)
        assert {a: v for a, v in params().items() if a != target} == peer_params
        output["parameter_scope"] = params()
        service(target, "restart")
        stop.wait(5)
        for t in transports.values(): t.send({"op":"refresh"})
        wait(lambda: params()[target] == 2. and counts()[target]>10)
        output["saved_parameter_after_restart"] = params()
        service(aliases[0], "stop"); stopped = True
        stop.wait(2)
        before = counts()
        stop.wait(6)
        after = counts()
        delta = {a: after[a]-before[a] for a in aliases}
        assert delta[aliases[0]] == 0, delta
        assert all(delta[a] > 0 for a in aliases[1:]), delta
        output["frames_while_d430_stopped"] = delta
        service(aliases[0], "start"); stopped = False
        wait(lambda: counts()[aliases[0]] > after[aliases[0]] + 15, timeout=25)
        output["d430_resumed"] = True
        output["passed"] = True
    except Exception as exc:
        errors.append(repr(exc)); output["passed"] = False
    finally:
        if stopped: service(aliases[0], "start")
        if original is not None:
            transports[target].send({"op":"set", "camera":target, "name":"diagnostics_period", "value":original, "persist":True})
            try: wait(lambda: params()[target] == original)
            except Exception as exc: errors.append("Restore: "+repr(exc))
        output["errors"] = errors
        output["passed"] = bool(output.get("passed") and not errors)
        stop.set()
        for thread in threads: thread.join(10)
        path = Path("diagnostics/realsense_multi/isolation_validation.json")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(output, indent=2))
    print(json.dumps(output, indent=2))
    return 0 if output["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
