"""Isolated-domain, bounded 720p60 transport comparison; no hardware access."""
import argparse
from array import array
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def worker(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init();node=Node('dds_benchmark_'+args.worker)
    count=0;missing=0;last=None;first_time=None;last_time=None;max_gap=0.
    start=time.monotonic();cpu_start=time.process_time()
    if args.worker=='publisher':
        pub=node.create_publisher(Image,'/dds_benchmark/image',qos_profile_sensor_data)
        while pub.get_subscription_count()<2 and time.monotonic()-start<12:
            rclpy.spin_once(node,timeout_sec=.05)
        if pub.get_subscription_count()!=2:raise RuntimeError('Both benchmark readers must be discovered')
        msg=Image(height=720,width=1280,encoding='rgb8',step=3840,data=array('B',[73])*(720*1280*3))
        next_at=time.monotonic()
        for i in range(600):
            msg.header.frame_id=str(i);msg.header.stamp=node.get_clock().now().to_msg()
            pub.publish(msg);count+=1;next_at+=1/60
            time.sleep(max(0.,next_at-time.monotonic()))
        time.sleep(.5)
    else:
        def receive(msg):
            nonlocal count,missing,last,first_time,last_time,max_gap
            now=time.monotonic();seq=int(msg.header.frame_id)
            if last is not None:missing+=max(0,seq-last-1);max_gap=max(max_gap,now-last_time)
            if first_time is None:first_time=now
            assert len(msg.data)==720*1280*3 and msg.data[0]==73 and msg.data[-1]==73
            count+=1;last=seq;last_time=now
        sub=node.create_subscription(Image,'/dds_benchmark/image',receive,qos_profile_sensor_data)
        while time.monotonic()-start<25 and last!=599:
            rclpy.spin_once(node,timeout_sec=.05)
    maps=Path('/proc/self/maps').read_text()
    report=dict(count=count,missing=missing,last=last,max_gap_s=max_gap,cpu_seconds=time.process_time()-cpu_start,
                elapsed_s=time.monotonic()-start,shm_mapped='/dev/shm/fastrtps_' in maps,
                passed=count==600 and missing==0)
    args.output.write_text(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--profile',type=Path)
    parser.add_argument('--worker',choices=['publisher','reader1','reader2'])
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    if args.worker:return worker(args)
    args.output.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,ROS_DOMAIN_ID='98',ROS_LOCALHOST_ONLY='0',
             FASTRTPS_DEFAULT_PROFILES_FILE=str(args.profile.resolve()))
    env.pop('FASTDDS_DEFAULT_PROFILES_FILE',None)
    processes=[]
    try:
        for name in ('reader1','reader2','publisher'):
            processes.append(subprocess.Popen([sys.executable,'-m','tools.benchmark_local_dds','--worker',name,
                 '--output',str(args.output/(name+'.json'))],env=env))
        for p in processes:
            if p.wait(timeout=35):raise RuntimeError('Benchmark child failed')
    finally:
        for p in processes:
            if p.poll() is None:p.terminate();p.wait(timeout=5)
    reports={name:json.loads((args.output/(name+'.json')).read_text()) for name in ('publisher','reader1','reader2')}
    print(json.dumps(reports),flush=True)


if __name__=='__main__':main()
