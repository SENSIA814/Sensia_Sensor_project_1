import json
import pytest
from realsense_multi.config import (validate, resolve, valid_alias, defaults, runtime_config,
    camera_paths, atomic_write)


def camera(alias="cam_a", serial="123"):
    return {"alias": alias, "serial": serial, "namespace": "/camera/" + alias,
        "capabilities": dict.fromkeys(("color", "depth", "infra1", "infra2", "gyro", "accel"), True)}


def inventory(usb="3.2", color=True):
    profiles = []
    for stream, fmt, widths, fps in [("color", "rgb8", [(640,480),(424,240)], [15,30,60]),
        ("depth", "z16", [(640,480),(480,270)], [15,30]),
        ("infrared", "y8", [(640,480),(480,270)], [15,30])]:
        if stream == "color" and not color:
            continue
        for w,h in widths:
            for f in fps:
                for index in ([1,2] if stream == "infrared" else [0]):
                    profiles.append(dict(stream="stream."+stream, format="format."+fmt,
                        width=w, height=h, fps=f, index=index))
    return {"device": {"camera_info.usb_type_descriptor": usb}, "sensors": [{"profiles": profiles}]}


def test_registry_rejects_identity_collisions_and_traversal():
    for alias in ("../camera", "cam;cmd", "Cam", "", "a/b"):
        with pytest.raises(ValueError): valid_alias(alias)
    with pytest.raises(ValueError): validate([camera(), camera("cam_b")])
    with pytest.raises(ValueError): validate([camera(), camera(serial="456")])
    c = camera(); c["namespace"] = "/camera/another"
    with pytest.raises(ValueError): validate([c])


def test_serial_alias_and_configuration_are_isolated(tmp_path):
    a, b = camera(), camera("cam_b", "456")
    atomic_write(tmp_path / "cameras.json", json.dumps({"cameras": [a,b]}))
    assert resolve("123", tmp_path) == resolve("cam_a", tmp_path)
    assert resolve("456", tmp_path) == b
    pa, pb = camera_paths(a, tmp_path), camera_paths(b, tmp_path)
    atomic_write(pa["config"], "exposure: 10\n")
    atomic_write(pb["config"], "exposure: 20\n")
    atomic_write(pa["config"], "exposure: 30\n")
    assert pb["config"].read_text() == "exposure: 20\n"
    with pytest.raises(ValueError): resolve("unknown", tmp_path)


def test_usb2_fallback_preserves_rgb60_intent_and_serial():
    c = camera(); saved = defaults(c)
    saved.update(serial_no="wrong", camera_name="another", tf_prefix="other/")
    active, changes = runtime_config(c, saved, inventory("2.1"))
    assert active["serial_no"] == "123"
    assert active["camera_name"] == "cam_a" and active["tf_prefix"] == ""
    assert active["rgb_camera.color_profile"] == "424,240,15"
    assert active["depth_module.depth_profile"] == "480,270,15"
    assert saved["rgb_camera.color_profile"] == "640,480,60"
    assert len(changes) == 3
    active, changes = runtime_config(c, saved, inventory("3.2"))
    assert active["rgb_camera.color_profile"] == "640,480,60" and not changes


def test_depth_only_module_cannot_enable_unavailable_sensors():
    c = camera(); saved = defaults(c)
    active, _ = runtime_config(c, saved, inventory(color=False))
    assert not active["enable_color"] and not active["enable_gyro"] and not active["enable_accel"]
    assert not active["align_depth.enable"]
    assert active["enable_depth"] and active["enable_infra1"] and active["enable_infra2"]


def test_legacy_mount_names_bind_to_serial_and_preserve_physical_sdk_distinction():
    from realsense_multi.identities import named_camera
    expected = {"234222303969": ("head_d457", "Head D457", "RealSense D457"),
        "235422300386": ("chassis_d457", "Chassis D457", "RealSense D457"),
        "143322073322": ("chest_d430", "Chest D430", "RealSense D430")}
    records = []
    for serial, (alias, label, model) in expected.items():
        original = {**camera("old_"+serial, serial), "model": "RealSense D455" if "d457" in alias else "RealSense D430"}
        renamed = named_camera(original)
        assert renamed["alias"] == alias and renamed["display_name"] == label
        assert renamed["model"] == model and renamed["sdk_model"] == original["model"]
        assert renamed["serial"] == serial and renamed["capabilities"] == original["capabilities"]
        assert renamed["namespace"] == "/camera/" + alias
        assert named_camera(renamed) == renamed
        records.append(renamed)
    validate(records)


def test_explicit_head_mount_survives_refresh_of_legacy_serial():
    from realsense_multi.identities import named_camera
    moved = {**camera("head_d457", "235422300386"), "model": "RealSense D455",
             "display_name": "Head RealSense D455", "mount_override": True}
    refreshed = named_camera(moved)
    assert refreshed["alias"] == "head_d457" and refreshed["namespace"] == "/camera/head_d457"
    assert refreshed["display_name"] == moved["display_name"]


def test_unknown_camera_keeps_its_assigned_identity():
    from realsense_multi.identities import named_camera
    original = {**camera("tool_camera", "987654"), "model": "RealSense D435"}
    renamed = named_camera(original)
    assert renamed["alias"] == "tool_camera" and renamed["model"] == "RealSense D435"


def oak_camera(**capabilities):
    c = camera("chassis_oak_d_pro", "MXID1234")
    c["backend"] = "oak"
    c["capabilities"].update(aligned_depth=True, pointcloud=True, imu=True)
    c["capabilities"].update(capabilities)
    return c


def test_acceptance_rates_follow_active_backend_and_enabled_streams():
    from realsense_multi.streams import acquisition_rates
    active = dict(fps=10, imu_hz=80)
    oak = oak_camera()
    rates = acquisition_rates(oak, active)
    assert rates == {"color/image_raw": 10, "depth/image_rect_raw": 10,
        "infra1/image_rect_raw": 10, "infra2/image_rect_raw": 10,
        "aligned_depth_to_color/image_raw": 10, "depth/color/points": 10,
        "gyro/sample": 80, "accel/sample": 80, "imu": 80}
    split = acquisition_rates(oak, dict(fps=30, rgb_fps=60, imu_hz=100))
    assert split["color/image_raw"] == 60
    assert all(split[k] == 30 for k in ("depth/image_rect_raw", "aligned_depth_to_color/image_raw",
                                       "infra1/image_rect_raw", "infra2/image_rect_raw", "depth/color/points"))
    with pytest.raises(ValueError):
        acquisition_rates(oak, {})
    caps = oak_camera(imu=False, gyro=False, accel=False, pointcloud=False)
    del caps["capabilities"]["aligned_depth"]  # Do not infer OAK derived streams.
    assert set(acquisition_rates(caps, active)) == {
        "color/image_raw", "depth/image_rect_raw", "infra1/image_rect_raw", "infra2/image_rect_raw"}
    head = camera("head_d457", "235422300386")
    active, _ = runtime_config(head, defaults(head), inventory("2.1"))
    head_rates = acquisition_rates(head, active)
    assert head_rates["depth/color/points"] == head_rates["aligned_depth_to_color/image_raw"] == 15
    assert head_rates["color/image_raw"] == head_rates["infra1/image_rect_raw"] == 15
    assert "gyro/sample" not in head_rates


def test_monitor_follows_registered_capture_services(monkeypatch):
    from s600_sensors import installation
    cameras = [camera("head_d457", "235422300386"), camera("chest_d430", "143322073322"), oak_camera(),
               {"alias": "left_wrist_rgb", "backend": "uvc"}, {"alias": "right_wrist_rgb", "backend": "uvc"}]
    monkeypatch.setattr(installation, "load_registry", lambda: cameras)
    units = installation.capture_units()
    assert "oak-camera@chassis_oak_d_pro.service" in units and "realsense-camera@head_d457.service" in units
    assert "realsense-camera@chassis_oak_d_pro.service" not in units
    assert len(set(units)) == 7
    cameras.pop()
    with pytest.raises(ValueError, match="right_wrist_rgb"):
        installation.capture_units()


def test_oak_uses_public_topics_and_filters_stale_real_sense_diagnostics(monkeypatch):
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from realsense_multi import client
    from sensor_msgs.msg import Image, PointCloud2

    c = oak_camera(aligned_depth=False, imu=False)
    monkeypatch.setattr(client, "resolve", lambda selector: c)
    monkeypatch.setattr(client.Node, "__init__", lambda *_: None)
    monkeypatch.setattr(client.Node, "create_timer", lambda *_: None)
    monkeypatch.setattr(client.Node, "get_topic_names_and_types", lambda *_: [])
    monkeypatch.setattr(client.Node, "create_subscription", lambda self, cls, topic, *_: (cls, topic))
    node = client.CameraClient(c["serial"])
    subs = node.subscriptions_by_topic
    assert subs["color/image_raw"] == (Image, "/camera/chassis_oak_d_pro/color/image_raw")
    assert subs["depth/color/points"] == (PointCloud2, "/camera/chassis_oak_d_pro/depth/color/points")
    assert "aligned_depth_to_color/image_raw" not in subs and "imu" not in subs
    assert "depth/camera_info" in subs and "gyro/sample" in subs
    filtered = client.CameraClient(c["alias"], streams=["depth/image_rect_raw"])
    assert set(filtered.subscriptions_by_topic) == {"depth/image_rect_raw"}
    stale = SimpleNamespace(hardware_id="235422300386", name="chassis_oak_d_pro: old diagnostics")
    current = SimpleNamespace(hardware_id=c["serial"], name="chassis_oak_d_pro: DepthAI")
    node._health(SimpleNamespace(status=[stale]))
    assert "diagnostics" not in node.latest
    node._health(SimpleNamespace(status=[stale, current]))
    assert node.latest["diagnostics"].status == [current]


def test_remote_oak_validation_accepts_native_parameter_set_and_requires_live_frames(monkeypatch):
    import zlib
    import cv2
    import numpy as np
    from realsense_multi import verify

    c = oak_camera(depth=False, infra1=False, infra2=False, gyro=False, accel=False,
                   imu=False, aligned_depth=False, pointcloud=False)
    topic = c["namespace"] + "/color/image_raw"
    active = {"fps": 10}
    hello = {"inventory": {"device": {"mxid": c["serial"]}}, "startup": {"active_config": active}}
    state = {"serial": c["serial"], "parameters": {"mxid": c["serial"], **active},
             "rates": {topic: {"hz": 10., "age": .01}},
             "details": {"/tf_static": {"transforms": [{"child_frame_id": "chassis_oak_d_pro_color_optical_frame"}]},
                         "/diagnostics": {"status": [{"hardware_id": c["serial"]}]}}}
    jpg = cv2.imencode(".jpg", np.full((8, 8, 3), 128, np.uint8))[1].tobytes()

    class Preview:
        def __init__(self, **_):
            self.eof, self.error = False, ""

        def connect(self):
            pass

        def poll(self, *_):
            self.eof = True
            frames = [({"type": "image", "topic": topic, "frame": "chassis_oak_d_pro_color_optical_frame"}, jpg)] * 5
            return [({"type": name}, zlib.compress(json.dumps(obj).encode()))
                    for name, obj in (("hello", hello), ("state", state))] + frames

        def close(self):
            pass

    monkeypatch.setattr(verify, "Transport", Preview)
    assert verify.check(c, 15, "", "")["passed"]
    state["parameters"]["mxid"] = "another"
    state["rates"][topic]["age"] = 3
    failed = verify.check(c, 15, "", "")
    assert not failed["passed"]
    assert any("hardware identity mismatch" in error for error in failed["errors"])
    assert any("Low or stale rate" in error for error in failed["errors"])
