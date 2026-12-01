from s600_sensors.camera_watchdog import StreamWatchdog
from s600_sensors.camera_watchdog import usb_identity


def test_usb_presence_uses_asic_id_only_for_the_bound_camera():
    inventory={'device':{'camera_info.serial_number':'module123','camera_info.asic_serial_number':'asic456'}}
    assert usb_identity({'serial':'module123'},inventory)=='asic456'
    assert usb_identity({'serial':'other'},inventory) is None


def test_no_recovery_during_startup_and_advancing_frames_stay_healthy():
    watch=StreamWatchdog(('color','infra1'),0)
    assert not watch.stalled(29)
    for t in range(1,65):
        watch.observe({'color':t*60,'infra1':t*30},t)
        assert not watch.stalled(t)


def test_diagnostics_heartbeat_cannot_hide_frozen_source_frames():
    watch=StreamWatchdog(('color','infra1'),0)
    for t in range(1,45):watch.observe({'color':t*60,'infra1':300},t)
    assert watch.stalled(44)==['infra1']
    watch.observe({'color':2700,'infra1':330},45)
    assert not watch.stalled(45)


def test_disabled_stream_and_driver_counter_reset_are_handled():
    watch=StreamWatchdog(('color','infra1'),0)
    watch.observe({'color':200,'infra1':100},29)
    watch.observe({'color':260},40)
    assert not watch.stalled(40)
    watch.observe({'color':1},45)
    assert not watch.stalled(45)
    assert watch.stalled(54)==['color']


def test_no_diagnostics_is_a_failure_even_though_process_exists():
    watch=StreamWatchdog(('depth',),0)
    assert watch.stalled(31)==['depth']
