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


def test_mount_names_bind_to_serial_and_preserve_physical_sdk_distinction():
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


def test_unknown_camera_keeps_its_assigned_identity():
    from realsense_multi.identities import named_camera
    original = {**camera("tool_camera", "987654"), "model": "RealSense D435"}
    renamed = named_camera(original)
    assert renamed["alias"] == "tool_camera" and renamed["model"] == "RealSense D435"
