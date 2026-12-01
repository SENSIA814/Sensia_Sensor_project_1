import json
import pytest
from realsense_multi.config import validate, resolve, atomic_write, binding_id, service_unit
from uvc_camera.device import parse_controls, parse_profiles, profile_tuple, validate_control, startup_controls


def camera(alias, port):
    return {"alias":alias, "namespace":"/camera/"+alias, "backend":"uvc", "serial":"unknown",
        "usb_id":"0c45:64ab", "device_path":f"/dev/v4l/by-path/platform-pci-0000:07:00.0-usb-0:{port}:1.0-video-index0"}


def test_duplicate_factory_ids_are_isolated_by_port(tmp_path):
    left, right = camera("left_wrist_rgb","2.1"), camera("right_wrist_rgb","1")
    validate([left,right])
    assert binding_id(left)!=binding_id(right)
    assert service_unit(left)=="uvc-camera@left_wrist_rgb.service"
    atomic_write(tmp_path/"cameras.json",json.dumps({"cameras":[left,right]}))
    assert resolve("left_wrist_rgb",tmp_path)==left
    with pytest.raises(ValueError): resolve("unknown",tmp_path)
    with pytest.raises(ValueError): validate([left,{**right,"device_path":left["device_path"]}])
    with pytest.raises(ValueError): validate([{**left,"device_path":"/dev/video8"}])
    with pytest.raises(ValueError): validate([{**left,"device_path":left["device_path"]+";cmd"}])


CONTROLS = '''
                     brightness 0x00980900 (int) : min=0 max=255 step=1 default=128 value=128
        white_balance_automatic 0x0098090c (bool) : default=1 value=1
      white_balance_temperature 0x0098091a (int) : min=2800 max=6500 step=1 default=4000 value=4000 flags=inactive
                  auto_exposure 0x009a0901 (menu) : min=0 max=3 default=3 value=3
                                1: Manual Mode
                                3: Aperture Priority Mode
         exposure_time_absolute 0x009a0902 (int) : min=10 max=2500 step=1 default=156 value=156 flags=inactive
'''


def test_control_validation_rejects_inactive_and_invalid_menu_values():
    controls=parse_controls(CONTROLS)
    assert controls["auto_exposure"]["menu"]=={1:"Manual Mode",3:"Aperture Priority Mode"}
    assert controls["white_balance_temperature"]["inactive"]
    validate_control("brightness",129,controls,{})
    with pytest.raises(ValueError): validate_control("brightness",300,controls,{})
    with pytest.raises(ValueError): validate_control("auto_exposure",2,controls,{})
    with pytest.raises(ValueError): validate_control("white_balance_automatic",1,controls,{})
    with pytest.raises(ValueError): validate_control("exposure_time_absolute",100,controls,{"auto_exposure":3})
    validate_control("exposure_time_absolute",100,controls,{"auto_exposure":1})
    with pytest.raises(ValueError): validate_control("white_balance_temperature",4000,controls,{})


def test_startup_does_not_set_manual_values_while_automatic_mode_active():
    values={"auto_exposure":3,"exposure_time_absolute":156,"white_balance_automatic":True,
        "white_balance_temperature":4000,"brightness":128}
    automatic, rest=startup_controls(values)
    assert automatic=={"auto_exposure":3,"white_balance_automatic":True}
    assert rest=={"brightness":128}
    values.update(auto_exposure=1,white_balance_automatic=False)
    assert startup_controls(values)[1]["exposure_time_absolute"]==156


def test_profile_validation_uses_hardware_format_and_frame_rate():
    profiles=parse_profiles("""
    [0]: 'MJPG' (Motion-JPEG, compressed)
        Size: Discrete 1280x720
            Interval: Discrete 0.017s (60.000 fps)
    [1]: 'YUYV' (YUYV 4:2:2)
        Size: Discrete 1280x720
            Interval: Discrete 0.100s (10.000 fps)
    """)
    assert profile_tuple("1280,720,60",profiles)==(1280,720,60)
    with pytest.raises(ValueError): profile_tuple("1280,720,10",profiles)
    with pytest.raises(ValueError): profile_tuple("1280,720,30",profiles)
    with pytest.raises(ValueError): profile_tuple("1280,720,60;cmd",profiles)


def test_usb_recovery_targets_one_device_and_rejects_identity_changes(tmp_path, monkeypatch):
    from pathlib import Path
    from uvc_camera import recover
    video=tmp_path/"video8";video.touch()
    binding=tmp_path/"binding";binding.symlink_to(video)
    usb=tmp_path/"usb"/"5-1";usb.mkdir(parents=True)
    interface=usb/"5-1:1.0";interface.mkdir()
    for name,value in {"idVendor":"0c45","idProduct":"64ab","bDeviceClass":"ef","busnum":"5","devnum":"2"}.items():
        (usb/name).write_text(value)
    sysroot=tmp_path/"video4linux";(sysroot/"video8").mkdir(parents=True)
    (sysroot/"video8"/"device").symlink_to(interface)
    monkeypatch.setattr(recover,"Path",lambda p:sysroot if p=="/sys/class/video4linux" else Path(p))
    c={"backend":"uvc","device_path":str(binding),"usb_id":"0c45:64ab"}
    assert recover.usb_address(c)=="005/002"
    (usb/"idProduct").write_text("ffff")
    with pytest.raises(ValueError):recover.usb_address(c)
    (usb/"idProduct").write_text("64ab");(usb/"bDeviceClass").write_text("09")
    with pytest.raises(ValueError):recover.usb_address(c)
    with pytest.raises(ValueError):recover.usb_address({**c,"backend":"realsense"})
