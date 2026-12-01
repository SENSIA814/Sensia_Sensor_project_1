"""Prefer IMU/lidar acquisition over previews using ordinary CFS nice priority."""
import json
from pathlib import Path
import subprocess
import tempfile
import time

UNITS={'n300-imu.service':'n300_imu','mid360-lidar.service':'mid360_lidar'}


def main():
    content='[Service]\nNice=-5\n'
    backup={};updated={}
    root=Path(__file__).resolve().parent.parent
    for unit in UNITS:
        target=Path('/etc/systemd/system')/(unit+'.d')/'30-sensor-priority.conf'
        backup[unit]=dict(path=str(target),before=target.read_text() if target.exists() else None)
    folder=root/'backups';folder.mkdir(exist_ok=True)
    record=folder/('priority-before-'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    record.write_text(json.dumps(backup,indent=2))
    with tempfile.NamedTemporaryFile(mode='w',prefix='sensor_priority_') as f:
        f.write(content);f.flush()
        for info in backup.values():
            subprocess.run(['sudo','-n','install','-D','-m','644',f.name,info['path']],check=True)
    subprocess.run(['sudo','-n','systemctl','daemon-reload'],check=True)
    # Apply to this unit's current threads without stopping capture or resetting ESKF.
    for unit,module in UNITS.items():
        tids=[];pids=[]
        for directory in Path('/proc').glob('[0-9]*'):
            try:
                groups=(directory/'cgroup').read_text()
                cmd=(directory/'cmdline').read_bytes().replace(b'\0',b' ').decode()
                if '/'+unit not in groups or '-m '+module+'.' not in cmd:continue
                pids.append(int(directory.name))
                tids.extend(p.name for p in (directory/'task').iterdir() if p.name.isdigit())
            except (OSError,UnicodeError):continue
        if tids:subprocess.run(['sudo','-n','renice','-n','-5','-p',*tids],check=True,stdout=subprocess.DEVNULL)
        updated[unit]=dict(pids=pids,thread_count=len(tids))
    print(json.dumps(dict(backup=str(record),updated=updated,nice=-5,services_restarted=False)))


if __name__=='__main__':main()
