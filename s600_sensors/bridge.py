"""Bounded latest-data SSH preview; subscribes to independent ROS drivers."""
import argparse
import json
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger
from d457_camera.wire import packet
from d457_camera.native_receiver import create_receiver
from .client import N300Client, Mid360Client
from .cloud import preview_points
from .cloud_wire import encode_cloud
from .control import run
from .messages import diagnostic_level


def diagnostic(msg):
    rows = []
    for s in msg.status:
        values = {}
        for v in s.values:
            try:
                values[v.key] = json.loads(v.value)
            except ValueError:
                values[v.key] = v.value
        rows.append(dict(level=diagnostic_level(s.level), name=s.name, message=s.message, values=values))
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cloud-points", type=int, default=18000)
    args = parser.parse_args()
    if not 100 <= args.cloud_points <= 100000:
        parser.error("cloud-points must be in 100..100000")
    stop = threading.Event()
    outgoing, controls, replies = queue.Queue(1), queue.Queue(16), queue.Queue(16)
    drops = 0
    def send(data):
        nonlocal drops
        try:
            outgoing.put_nowait(data)
        except queue.Full:
            try:
                outgoing.get_nowait()
                drops += 1
            except queue.Empty:
                pass
            outgoing.put_nowait(data)
    def writer():
        try:
            while not stop.is_set():
                try:
                    data = outgoing.get(timeout=.2)
                except queue.Empty:
                    continue
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
        except (OSError, BrokenPipeError):
            stop.set()
    def reader():
        try:
            while not stop.is_set():
                line = sys.stdin.buffer.readline(16385)
                if not line:
                    break
                if len(line) > 16384:
                    break
                try:
                    controls.put_nowait(json.loads(line))
                except (ValueError, queue.Full):
                    continue
        finally:
            stop.set()
    def execute(cmd):
        try:
            if cmd.get("op") == "configure":
                from .configuration import save
                changes = save(cmd.get("sensor"), cmd.get("changes"))
                reply = run(cmd.get("sensor"), "restart")
                reply["message"] = "已保存启动配置："+json.dumps(changes, ensure_ascii=False)+"\n"+reply["message"]
            else:
                reply = run(cmd.get("sensor"), cmd.get("action"))
        except Exception as exc:
            reply = dict(ok=False, message=str(exc))
        reply["id"] = cmd.get("id")
        try:
            replies.put_nowait(reply)
        except queue.Full:
            pass
    rclpy.init()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    imu = N300Client(selected=("sample", "diagnostics", "filter_diagnostics"))
    native,native_error = create_receiver()
    lidar = Mid360Client(selected=("imu", "diagnostics") if native else None)
    if native: native.subscribe('/mid360/points','sensor_msgs/msg/PointCloud2')
    reset = imu.create_client(Trigger, "/n300/recalibrate")
    executor = SingleThreadedExecutor()
    executor.add_node(imu)
    executor.add_node(lidar)
    threading.Thread(target=writer, daemon=True).start()
    threading.Thread(target=reader, daemon=True).start()
    next_frame = 0.
    job = None
    reset_future = None
    reset_deadline = 0.
    responses = []
    last_cloud = 0
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=.01)
            if reset_future is not None and time.monotonic() > reset_deadline:
                reset_future.cancel()
                reset_future = None
                responses.append(dict(ok=False, message="N300 reset service timed out"))
            if reset_future is not None and reset_future.done():
                try:
                    result = reset_future.result()
                    responses.append(dict(ok=result.success, message=result.message))
                except Exception as exc:
                    responses.append(dict(ok=False, message=str(exc)))
                reset_future = None
            if not controls.empty():
                cmd = controls.get_nowait()
                if not isinstance(cmd, dict):
                    responses.append(dict(ok=False, message="Expected command object"))
                elif cmd.get("op") == "recalibrate":
                    if reset.service_is_ready() and reset_future is None:
                        reset_future = reset.call_async(Trigger.Request())
                        reset_deadline = time.monotonic()+5
                    else:
                        responses.append(dict(ok=False, message="N300 reset service unavailable or busy"))
                elif cmd.get("op") in ("service", "configure"):
                    if job and job.is_alive():
                        responses.append(dict(ok=False, message="Service operation in progress"))
                    else:
                        job = threading.Thread(target=execute, args=(cmd,), daemon=True)
                        job.start()
                else:
                    responses.append(dict(ok=False, message="Unsupported operation"))
            while not replies.empty():
                responses.append(replies.get_nowait())
            responses = responses[-3:]
            for reply in responses:
                reply["message"] = reply.get("message", "")[-8000:]
            now = time.monotonic()
            if now < next_frame:
                continue
            next_frame = now + .1
            header = dict(type="sensors", board_monotonic=now, preview_drops=drops,
                          n300_rates=imu.rates(), mid360_rates=lidar.rates(), responses=responses[-6:])
            header['preview_receiver']='native-cpp' if native else 'python'
            header['preview_receiver_error']=native_error
            if native:
                rates=native.stats()
                if '/mid360/points' in rates: header['mid360_rates']['points']=rates['/mid360/points']
            if "sample" in imu.latest:
                header["n300"] = imu.json()
            for key, client in (("n300_diagnostics", imu), ("mid360_diagnostics", lidar)):
                if "diagnostics" in client.latest:
                    header[key] = diagnostic(client.latest["diagnostics"])
            if "filter_diagnostics" in imu.latest:
                header["n300_filter_diagnostics"] = diagnostic(imu.latest["filter_diagnostics"])
            if "imu" in lidar.latest:
                msg = lidar.latest["imu"]
                header["mid360_imu"] = dict(gyro=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
                                            accel=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z])
            cloud = b""
            if native:
                result=native.take('/mid360/points',last_cloud,args.cloud_points,lidar=True)
                if result:
                    meta,raw_cloud=result
                    last_cloud=meta['seq']
                    age=now-meta['received']
                    if age<=.5:
                        codec,cloud=encode_cloud(raw_cloud)
                        header['cloud']=dict(count=meta['shape'][0],source_count=meta['source_points'],
                            codec=codec,raw_bytes=len(raw_cloud),payload_bytes=len(cloud),frame=meta['frame'],
                            stamp_ns=meta['stamp_ns'],sequence=last_cloud,age=max(0.,age))
            if lidar.fresh("points") and lidar.sequences["points"] != last_cloud:
                msg = lidar.latest["points"]
                points = preview_points(msg, args.cloud_points)
                raw_cloud = points.tobytes()
                codec, cloud = encode_cloud(raw_cloud)
                last_cloud = lidar.sequences["points"]
                header["cloud"] = dict(count=len(points), source_count=msg.width*msg.height,
                    codec=codec, raw_bytes=len(raw_cloud), payload_bytes=len(cloud),
                    frame=msg.header.frame_id, stamp_ns=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,
                    sequence=last_cloud, age=lidar.age("points"))
            send(packet(header, cloud))
    finally:
        stop.set()
        executor.shutdown()
        if native: native.close()
        imu.destroy_node()
        lidar.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
