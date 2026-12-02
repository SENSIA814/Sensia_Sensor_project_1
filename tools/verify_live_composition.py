"""Read-only real-camera IPC and depth-to-point geometry acceptance."""
import argparse
import json
from pathlib import Path
import time
from types import SimpleNamespace
import numpy as np
import rclpy
from rosidl_runtime_py.convert import message_to_ordereddict
from realsense_multi.client import CameraClient
from d457_camera.component_receiver import ComponentReceiver
from d457_camera.pc_cloud import CloudBuilder
from d457_camera.wire import image_array


def verify(alias):
    node=CameraClient(alias,streams=('depth/camera_info',))
    receiver=ComponentReceiver(alias);prefix=node.prefix
    depth_topic=prefix+'depth/image_rect_raw';cloud_topic=prefix+'depth/color/points'
    receiver.subscribe(depth_topic,'sensor_msgs/msg/Image');receiver.subscribe(cloud_topic,'sensor_msgs/msg/PointCloud2')
    frames={};clouds={};after={};matches=[];builder=CloudBuilder();start=time.monotonic()
    try:
        while time.monotonic()-start<20 and len(matches)<5:
            node.poll(.01)
            for topic,cache in ((depth_topic,frames),(cloud_topic,clouds)):
                result=receiver.take(topic,after.get(topic,0),limit=18000)
                if result:
                    meta,data=result;cache[meta['stamp_ns']]=(meta,data);after[topic]=meta['seq']
                    while len(cache)>10:cache.pop(next(iter(cache)))
            info=node.latest.get('depth/camera_info')
            if info is None:continue
            for stamp in sorted(set(frames)&set(clouds)):
                dm,db=frames.pop(stamp);cm,cb=clouds.pop(stamp)
                depth=image_array(SimpleNamespace(**dm,data=db));ci=message_to_ordereddict(info)
                assert dm['encoding']=='16UC1' and ci['d']==[0.]*5
                builder.build(depth,ci,100000)
                points=np.frombuffer(cb,'<f4').reshape(cm['shape'])[:,:3]
                k=np.array(ci['k']).reshape(3,3)
                uv=np.rint(points[:,:2]/points[:,2,None]*[k[0,0],k[1,1]]+[k[0,2],k[1,2]]).astype(int)
                assert len(points)>1000 and np.all((uv>=0)&(uv<[depth.shape[1],depth.shape[0]]))
                ids=uv[:,1]*depth.shape[1]+uv[:,0]
                expected=builder.rays[ids]*(depth.ravel()[ids].astype(np.float32)*np.float32(.001))[:,None]
                error=float(np.abs(expected-points).max());assert error<1e-4,(alias,error)
                matches.append(dict(stamp_ns=stamp,points=len(points),max_xyz_error_m=error))
        stats=receiver.stats()
        assert len(matches)>=5,(alias,'Insufficient matching source stamps',len(matches),stats,list(frames),list(clouds))
        assert all(stats[t]['count']>0 and stats[t]['intra_process_count']==stats[t]['count'] for t in (depth_topic,cloud_topic)),stats
        return dict(passed=True,component=receiver.info,stats=stats,geometry=matches)
    finally:receiver.close();node.destroy_node()


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('cameras',nargs='*');args=p.parse_args()
    from realsense_multi.config import load_registry
    registered = {c['alias']: c for c in load_registry() if c.get('backend', 'realsense') == 'realsense'}
    cameras = args.cameras or list(registered)
    if not cameras or any(alias not in registered for alias in cameras):
        p.error('Select a registered RealSense camera for the in-process component check')
    rclpy.init()
    try:
        results={alias:verify(alias) for alias in cameras}
        result=dict(passed=True,cameras=results);args.output.write_text(json.dumps(result,indent=2));print(json.dumps(result))
    finally:rclpy.shutdown()


if __name__=='__main__':main()
