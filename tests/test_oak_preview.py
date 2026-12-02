import argparse
import json
import time
from types import SimpleNamespace

import numpy as np
import pytest


def test_registry_reload_replaces_camera_pane_and_clears_old_preview(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    widgets = pytest.importorskip("PyQt5.QtWidgets")
    from realsense_multi import app

    qapp = widgets.QApplication.instance() or widgets.QApplication([])
    monkeypatch.setattr(app.Window, "load", lambda self: None)
    monkeypatch.setattr(app.CameraWindow, "toggle", lambda self: None)
    monkeypatch.setattr(app.Monitor, "start", lambda self: None)
    window = app.Window(argparse.Namespace(host="localhost", user="test", screenshot=None, quit_after=0))
    caps = dict.fromkeys(("color", "depth", "infra1", "infra2", "gyro", "accel"), True)
    alias = "chassis_d457"
    original = dict(alias=alias, namespace="/camera/"+alias, serial="1234", capabilities=caps,
                    display_name="Chassis D457", model="RealSense D457")
    camera = dict(original)
    window.job = SimpleNamespace(readAllStandardOutput=lambda: json.dumps({"cameras":[camera]}).encode())
    try:
        window.loaded(0)
        old = window.panes[alias]
        index = window.tabs.indexOf(old)
        window.tabs.setCurrentWidget(old)
        old.images["old"] = object()
        camera.update(backend="oak", serial="14442C10ABCDEF1234", model="OAK-D Pro",
                      display_name="Chassis OAK-D Pro", capabilities=dict(caps, aligned_depth=False,
                      pointcloud=True, combined_imu=False))
        window.loaded(0)
        pane = window.panes[alias]
        assert pane is not old and pane.images == {}
        assert pane is window.tabs.currentWidget() and window.tabs.currentIndex() == index
        assert window.tabs.tabText(index) == camera["display_name"]
        assert pane.tabs.isTabEnabled(1) and not pane.tabs.isTabEnabled(2)
        assert pane.tabs.isTabEnabled(3) and "灰度" in pane.views["infra1"].title
        assert "MXID" in window.card_labels[alias].text()
        assert "DepthAI" in pane.info_select.itemText(1)
        pane.hello = {"inventory":{"device":{"usb_speed":"HIGH"}}}
        pane.state = {"details":{pane.prefix+"status":{"device":{"usb_speed":"SUPER"}}}}
        assert pane.usb_speed() == "SUPER"
        pane.hello["startup"] = {"active_config":{"fps":10}, "fallbacks":["HIGH: fps limited to 10"]}
        pane.worker = SimpleNamespace(isRunning=lambda: False, bytes=0,
            take=lambda: ({}, None, pane.state, pane.hello, []))
        pane.tick()
        assert "fps limited to 10" in pane.status.text()
        assert "10 FPS" in pane.summary.text()
        pane.worker = None
        window.loaded(0)
        assert window.panes[alias] is pane
        camera.update(alias="chassis_oak_d_pro", namespace="/camera/chassis_oak_d_pro")
        window.loaded(0)
        assert set(window.panes) == set(window.cards) == set(window.card_labels) == {"chassis_oak_d_pro"}
        assert window.tabs.currentWidget() is window.panes["chassis_oak_d_pro"]

    finally:
        del window.job
        window.close()
        qapp.processEvents()


def test_gui_verification_uses_active_streams_and_observed_freshness():
    from tools.verify_s600_sensor_gui import camera_result

    now = time.monotonic()
    prefix = "/camera/head_d457/"
    camera = dict(capabilities=dict(color=True, depth=True, infra1=True, infra2=True))
    config = {"enable_infra1": False, "enable_infra2": False}
    meta = dict(width=424, height=240, encoding="rgb8")
    frames = {prefix+"color/image_raw": (meta, None, now-0.6)}
    pane = SimpleNamespace(camera=camera, prefix=prefix, images=frames, state={},
                           hello={"startup":{"active_config":config}}, usb_speed=lambda: "2.1")
    assert camera_result(pane, False, now)["passed"]
    assert not camera_result(pane, True, now)["passed"]
    frames[prefix+"depth/image_rect_raw"] = (meta, None, now-0.6)
    assert camera_result(pane, True, now)["passed"]
    assert not camera_result(pane, True, now+3)["passed"]
    pane.hello["startup"]["profiles"] = {"color":{"width":640, "height":360}}
    assert not camera_result(pane, True, now)["passed"]


def test_oak_pc_cloud_uses_matching_rgb_and_eeprom_extrinsics():
    from d457_camera.app import Worker

    worker = Worker({"camera":"chassis_oak_d_pro", "cloud_points":100})
    prefix = "/camera/chassis_oak_d_pro/"
    now = time.monotonic()
    k = [10.,0.,1.,0.,10.,1.,0.,0.,1.]
    info = dict(width=3,height=3,k=k,d=[0.]*5,distortion_model="plumb_bob")
    extrinsics = {"rotation":np.eye(3).flatten(order="F").tolist(), "translation":[0.,0.,0.]}
    worker.state = {"namespace":prefix.rstrip("/"), "preview":{"cloud_backend":"pc","mode":"cloud",
                    "depth_scale_m":.001}, "details":{prefix+"depth/camera_info":info,
                    prefix+"color/camera_info":info, prefix+"extrinsics/depth_to_color":extrinsics}}
    worker.images[prefix+"depth/image_rect_raw"] = (
        {"stamp":10.0, "seq":1, "frame":"chassis_oak_d_pro_depth_optical_frame"},
        np.full((3,3),1000,np.uint16),now)
    bgr = np.full((3,3,3),[7,30,90],np.uint8)
    worker.cloud_colors.append(({"stamp":10.08},bgr,now))
    worker.make_pc_cloud(now)
    assert not worker.cloud[0]["colored"]
    worker.cloud_colors.append(({"stamp":10.01},bgr,now))
    worker.make_pc_cloud(now)
    assert worker.cloud[0]["colored"]
    assert np.all(worker.cloud[1][:,3:]==[90,30,7])
