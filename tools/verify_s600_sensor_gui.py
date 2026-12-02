"""Capture the live overview, sensor pages and one registered camera's images."""
import argparse
import json
from pathlib import Path
import sys
import time
from PyQt5 import QtCore, QtWidgets
from d457_camera.app import STYLE
from d457_camera.preview_policy import IMAGE_STREAMS, preview_streams
from realsense_multi.app import Window


def camera_result(pane, selected, now):
    """Check the frames requested by this page at the negotiated capture profile."""
    camera = pane.camera
    mode = "images" if selected else "summary"
    streams = preview_streams(mode, camera["capabilities"])
    startup = pane.hello.get("startup", {})
    config = startup.get("active_config", {})
    frames = {}
    for key, suffix in IMAGE_STREAMS.items():
        if suffix not in streams or config.get("enable_" + key) is False:
            continue
        frame = pane.images.get(pane.prefix + suffix)
        age = now - frame[2] if frame else None
        meta = frame[0] if frame else {}
        profile = startup.get("profiles", {}).get(key, {})
        size = [meta.get("width"), meta.get("height")] if frame else None
        matches = None
        if "width" in profile and "height" in profile:
            matches = size == [profile["width"], profile["height"]]
        frames[suffix] = dict(age_s=age, fresh=age is not None and age < 2.,
                              encoding=meta.get("encoding"), size=size, matches_capture_size=matches)
    return dict(backend=camera.get("backend", "realsense"), model=camera.get("model"),
                mode=pane.state.get("preview", {}).get("mode"), active_config=config,
                usb=pane.usb_speed(), frames=frames,
                passed=bool(frames) and all(f["fresh"] and f["matches_capture_size"] is not False
                                             for f in frames.values()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.135")
    parser.add_argument("--user", default="sunrise")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--camera", default="chassis_oak_d_pro", help="Camera detail page to exercise")
    parser.add_argument("--output", default="diagnostics/s600_sensors/gui")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    path = Path(args.output)
    path.mkdir(parents=True, exist_ok=True)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window = Window(argparse.Namespace(host=args.host,user=args.user,screenshot=None,quit_after=0))
    window.show()
    selected = None
    def select_camera():
        nonlocal selected
        pane = window.panes.get(args.camera)
        if pane and pane is not selected:
            window.tabs.setCurrentWidget(pane)
            pane.tabs.setCurrentIndex(0)
            selected = pane

    poll = QtCore.QTimer(window)
    poll.timeout.connect(select_camera)
    poll.start(250)
    passed = False
    def capture():
        nonlocal passed
        poll.stop()
        now = time.monotonic()
        cameras = {k:camera_result(p, p is selected, now) for k,p in window.panes.items()}
        if selected:
            window.grab().save(str(path/(selected.alias+"-images.png")))
        result = dict(n300_live=window.sensors.fresh("n300","sample"),
                      mid360_live=window.sensors.fresh("mid360","points"),
                      selected_camera=args.camera, camera_count=len(cameras), cameras=cameras,
                      state=window.sensors.state, camera_states={k:p.state for k,p in window.panes.items()})
        passed = bool(selected and len(cameras)==5 and result["n300_live"] and result["mid360_live"]
                      and all(c["passed"] for c in cameras.values()) and cameras[args.camera]["mode"]=="images")
        result["passed"] = passed
        for index, name in ((0,"overview"),(1,"n300"),(2,"mid360"),(3,"diagnostics")):
            window.tabs.setCurrentIndex(index)
            app.processEvents()
            window.grab().save(str(path/(name+".png")))
        (path/"result.json").write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps({k:v for k,v in result.items() if k not in ("state","camera_states")}))
        window.close()
    QtCore.QTimer.singleShot(int(args.seconds*1000),capture)
    app.exec_()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
