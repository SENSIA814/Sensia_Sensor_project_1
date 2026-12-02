"""Explicit per-camera activation and rollback of composed preview reception."""
import argparse
import json
import os
import time
from pathlib import Path
from .config import ROOT,STATE,resolve,atomic_write

INDEX=ROOT/'d457_camera/native/build/install/share/ament_index/resource_index/rclcpp_components/s600_preview_native'


def enabled(camera, directory=STATE, index=INDEX):
    if camera.get('backend','realsense') != 'realsense':
        return False,''
    path=Path(directory)/'preview_composition.json'
    config=json.loads(path.read_text()) if path.exists() else {}
    mode=os.environ.get('S600_CAMERA_COMPOSITION','configured')
    if mode not in ('configured','on','off'):raise ValueError('Invalid S600_CAMERA_COMPOSITION')
    requested=mode=='on' or (mode=='configured' and config.get(camera['alias']) is True)
    if requested and not Path(index).is_file():return False,'Preview component missing; standalone capture retained'
    return requested,''


def main():
    parser=argparse.ArgumentParser();parser.add_argument('cameras',nargs='+')
    parser.add_argument('--disable',action='store_true');args=parser.parse_args()
    cameras=[resolve(x) for x in args.cameras]
    if any(c.get('backend','realsense')!='realsense' for c in cameras):raise ValueError('Composition applies to RealSense C++ devices')
    if not args.disable and not INDEX.is_file():raise RuntimeError('Build the preview component before enabling')
    path=STATE/'preview_composition.json';old=path.read_text() if path.exists() else None
    config=json.loads(old) if old else {}
    backup=ROOT/'backups'/('composition-before-'+str(time.time_ns())+'.json')
    atomic_write(backup,json.dumps(dict(path=str(path),before=old),indent=2))
    for c in cameras:config[c['alias']]=not args.disable
    atomic_write(path,json.dumps(config,indent=2))
    print(json.dumps(dict(config=config,backup=str(backup),restart_required=[c['alias'] for c in cameras])))


if __name__=='__main__':main()
