from copy import deepcopy
import json
from types import SimpleNamespace

import pytest
from oak_camera import register
from oak_camera.register import plan
from realsense_multi.config import camera_paths, service_unit
from realsense_multi.identities import named_camera


def site():
    return [dict(alias=alias, namespace="/camera/" + alias, serial=serial, model="RealSense D457",
                 sdk_model="RealSense D455", display_order=order, capabilities={"color": True})
            for alias, serial, order in (("head_d457", "234222303969", 10),
                                         ("chassis_d457", "235422300386", 30))]


def oak():
    return dict(model="OAK-D-PRO", cameras=dict.fromkeys(("CAM_A", "CAM_B", "CAM_C")),
                imu="BMI270", mxid="testMXID", eeprom_product="OAK-D Pro AF", product="OAK-D-PRO-AF")


def test_preserve_names_and_realsense_move_after_rediscovery():
    previous = site()
    unchanged = deepcopy(previous)
    head, chassis = plan(previous, oak(), previous[1]["serial"], True)
    assert named_camera(head)["alias"] == "head_d457"
    assert head["serial"] == previous[1]["serial"] and head["model"] == "RealSense D455"
    assert chassis["namespace"] == "/camera/chassis_oak_d_pro" and chassis["serial"] == "testMXID"
    assert service_unit(chassis) == "oak-camera@chassis_oak_d_pro.service"
    assert service_unit(head) == "realsense-camera@head_d457.service"
    assert previous == unchanged
    assert plan(previous, oak(), previous[1]["serial"], False)[0] == previous[0]


def test_refuse_unverified_replacement_identity():
    previous = site()
    with pytest.raises(ValueError, match="binding"):
        plan(previous, oak(), "another-device", True)
    with pytest.raises(ValueError, match="EEPROM"):
        plan(previous, dict(oak(), model="OAK-D-LITE"), previous[1]["serial"], True)


@pytest.mark.parametrize("image_received", [True, False])
def test_rename_running_oak_preserves_settings_and_recovers_on_timeout(tmp_path, monkeypatch, image_received):
    new = plan(site(), oak(), site()[1]["serial"], False)[1]
    old = dict(new, alias="chassis_d457", namespace="/camera/chassis_d457")
    state = tmp_path / "state"
    registry = state / "cameras.json"
    old_dir = state / old["alias"]
    new_dir = state / new["alias"]
    old_dir.mkdir(parents=True)
    registry.write_text(json.dumps({"cameras": [old]}))
    settings = "ros__parameters:\n  fps: 30\n  rgb_fps: 60\n"
    (old_dir / "camera.yaml").write_text(settings)
    (old_dir / "inventory.json").write_text('{"mxid":"testMXID"}')
    (old_dir / "status.json").write_text('{"online":true}')
    monkeypatch.setattr(register, "ROOT", tmp_path)
    monkeypatch.setattr(register, "STATE", state)
    monkeypatch.setattr(register, "camera_paths", lambda camera: camera_paths(camera, state))
    old_unit, new_unit = service_unit(old), service_unit(new)
    flags = {old_unit: {"enabled", "active"}, new_unit: set()}

    def systemctl(action, unit, check=True):
        if action.startswith("is-"):
            return SimpleNamespace(returncode=0 if action[3:] in flags[unit] else 1)
        if action in ("start", "enable"):
            flags[unit].add({"start": "active", "enable": "enabled"}[action])
        else:
            flags[unit].discard({"stop": "active", "disable": "enabled"}[action])

    def first_frame(aliases):
        assert aliases == [new["alias"]]
        assert flags == {new_unit: {"enabled", "active"}, old_unit: set()}
        assert not (new_dir / "status.json").exists()
        if not image_received:
            raise TimeoutError

    monkeypatch.setattr(register, "systemctl", systemctl)
    monkeypatch.setattr(register, "wait_for_images", first_frame)
    if image_received:
        register.migrate([old], [new], None, False, None)
        expected, directory = new, new_dir
        assert not old_dir.exists()
    else:
        with pytest.raises(TimeoutError):
            register.migrate([old], [new], None, False, None)
        expected, directory = old, old_dir
        assert not new_dir.exists()
        assert flags == {old_unit: {"enabled", "active"}, new_unit: set()}
    assert json.loads(registry.read_text()) == {"cameras": [expected]}
    assert (directory / "camera.yaml").read_text() == settings
    assert json.loads((directory / "inventory.json").read_text())["mxid"] == "testMXID"
