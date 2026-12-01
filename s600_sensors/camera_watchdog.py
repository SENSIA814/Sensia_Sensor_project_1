"""Detect a live RealSense process that has stopped producing source frames."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import time


class StreamWatchdog:
    def __init__(self, expected, now, grace=30., timeout=8.):
        self.expected=set(expected);self.started=now;self.grace=grace;self.timeout=timeout
        self.counters={};self.advanced={}

    def observe(self, counters, now):
        if not counters:return
        # The driver removes disabled streams from its diagnostic tasks.
        self.expected=set(counters)
        for name,value in counters.items():
            if self.counters.get(name)!=value:self.advanced[name]=now
        self.counters=dict(counters)

    def stalled(self, now):
        if now-self.started<self.grace:return []
        return sorted(k for k in self.expected if now-self.advanced.get(k,self.started)>self.timeout)


def usb_identity(camera, inventory):
    device=inventory.get('device',{})
    if device.get('camera_info.serial_number')!=camera['serial']:return None
    # RealSense's USB descriptor uses the ASIC serial, not the module serial.
    return device.get('camera_info.asic_serial_number') or device.get('camera_info.firmware_update_id') or camera['serial']


def install():
    import getpass
    root=Path(__file__).resolve().parent.parent
    target=Path('/etc/systemd/system/s600-camera-watchdog.service')
    backup=root/'backups'/('watchdog-before-'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    backup.parent.mkdir(exist_ok=True)
    backup.write_text(json.dumps(dict(path=str(target),before=target.read_text() if target.exists() else None)))
    unit=f'''[Unit]
Description=S600 RealSense source-frame watchdog
After=network-online.target

[Service]
Type=simple
User={getpass.getuser()}
WorkingDirectory={root}
Environment=ROS_DOMAIN_ID=99
Environment=OPENBLAS_NUM_THREADS=1
ExecStart=/bin/bash -c 'source {root}/d457_camera/env.sh; exec python3 -u -m s600_sensors.camera_watchdog'
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=8

[Install]
WantedBy=multi-user.target
'''
    subprocess.run(['sudo','-n','tee',str(target)],input=unit,text=True,stdout=subprocess.DEVNULL,check=True)
    subprocess.run(['sudo','-n','systemctl','daemon-reload'],check=True)
    subprocess.run(['sudo','-n','systemctl','enable','--now',target.name],check=True)
    print(json.dumps(dict(backup=str(backup),unit=target.name)))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--install',action='store_true');args=parser.parse_args()
    if args.install:return install()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from diagnostic_msgs.msg import DiagnosticArray
    from realsense_multi.config import load_registry,service_unit,camera_paths
    cameras={c['alias']:c for c in load_registry() if c.get('backend','realsense')=='realsense'}
    units={a:service_unit(c) for a,c in cameras.items()}
    rclpy.init();node=Node('s600_camera_watchdog')
    watches={};identities={};last_action={};events=[]
    state_path=Path(__file__).resolve().parent.parent/'realsense_config'/'watchdog_status.json'

    def receive(msg):
        now=time.monotonic()
        for alias in cameras:
            counters={}
            for row in msg.status:
                if not row.name.startswith(alias+':'):continue
                values={v.key:v.value for v in row.values}
                if 'Events since startup' in values:
                    counters[row.name.split(':',1)[1].strip()]=int(values['Events since startup'])
            if alias in watches:watches[alias].observe(counters,now)

    sub=node.create_subscription(DiagnosticArray,'/diagnostics',receive,qos_profile_sensor_data)

    def check():
        now=time.monotonic()
        raw=subprocess.check_output(['systemctl','show',*units.values(),'-p','Id','-p','MainPID','-p','ActiveState'],text=True,timeout=3)
        statuses={r['Id']:r for r in (dict(line.split('=',1) for line in b.splitlines() if '=' in line) for b in raw.strip().split('\n\n'))}
        serials=set()
        for path in Path('/sys/bus/usb/devices').glob('*/serial'):
            try:serials.add(path.read_text().strip())
            except OSError:pass
        result={}
        for alias,camera in cameras.items():
            info=statuses[units[alias]]
            try:device_id=usb_identity(camera,json.loads(camera_paths(camera)['inventory'].read_text()))
            except (OSError,ValueError):device_id=None
            identity=(info['MainPID'],info['ActiveState'],device_id in serials)
            if identity!=identities.get(alias):
                watches[alias]=StreamWatchdog([k for k,v in camera['capabilities'].items() if v],now)
                identities[alias]=identity
            stalled=watches[alias].stalled(now)
            result[alias]=dict(pid=identity[0],active=identity[1],usb_present=identity[2],stalled=stalled)
            if identity[1]!='active' or not identity[2] or not stalled or now-last_action.get(alias,-1e9)<60:continue
            # Only an already active, present but stalled device is recovered.
            # try-restart never starts a device the user intentionally stopped.
            event=dict(at=datetime.now().astimezone().isoformat(),camera=alias,stalled=stalled)
            node.get_logger().error('Source frames stalled; recovering only '+alias+': '+str(stalled))
            request=subprocess.run(['sudo','-n','systemctl','--no-block','try-restart',units[alias]],capture_output=True,text=True,timeout=5)
            event.update(returncode=request.returncode,error=request.stderr)
            events.append(event);events[:]=events[-50:];last_action[alias]=now
        temp=state_path.with_suffix('.tmp')
        temp.write_text(json.dumps(dict(at=time.time(),cameras=result,recoveries=events),indent=2));temp.replace(state_path)

    timer=node.create_timer(1.,check)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
