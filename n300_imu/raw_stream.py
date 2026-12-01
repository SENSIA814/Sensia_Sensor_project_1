"""S600 acquisition only: dedicated serial reader, bounded queue, no NumPy/GUI."""

import argparse
import base64
import glob
import json
import os
import queue
import select
import signal
import sys
import threading
import time

from .protocol import Parser
from .stream import DEFAULT_BAUD, DEFAULT_DEVICE, SerialPort, emit
from .timing import LinkTiming


def run(args):
    if args.device=='auto':
        devices=sorted(glob.glob('/dev/serial/by-id/*'))
        if len(devices)!=1:raise RuntimeError(f'需要明确指定 --device；候选串口：{devices}')
        args.device=devices[0]
    port=SerialPort(args.device,args.baud)
    parser=Parser();timing=LinkTiming();chunks=queue.Queue(maxsize=1024)
    stopping=threading.Event();reader_errors=[];peak=[0]
    def reader():
        try:
            while not stopping.is_set():
                if not select.select([port.fd],[],[],.1)[0]:continue
                data=os.read(port.fd,4096);received=time.monotonic_ns()
                if not data:raise RuntimeError('IMU 串口已断开')
                try:chunks.put((received,data),timeout=.5)
                except queue.Full:raise RuntimeError('Raw acquisition queue full; consumer cannot keep up')
                peak[0]=max(peak[0],chunks.qsize())
        except Exception as exc:reader_errors.append(str(exc));stopping.set()
    worker=threading.Thread(target=reader,name='imu-serial-reader',daemon=True)
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:stopping.set())
    start=last_valid=last_status=time.monotonic();commands=b'';maximum_queue_lag=0.
    emit(dict(type='hello',device=args.device,baud=args.baud,pid=os.getpid(),protocol='HI91',
              expected_rate_hz=500,algorithm_location='PC',raw_reader_thread=True,
              sensor_frame='RFU',euler_order='ZXY / Rz(yaw) Rx(pitch) Ry(roll)',
              yaw_reference='startup relative',device_commands_sent=0))
    worker.start()
    try:
        while not stopping.is_set():
            if args.duration and time.monotonic()-start>=args.duration:break
            if args.stdio_control and select.select([sys.stdin.fileno()],[],[],0)[0]:
                part=os.read(sys.stdin.fileno(),4096)
                if not part:break
                commands+=part
                if len(commands)>8192:raise RuntimeError('Control input too long')
                while b'\n' in commands:
                    line,commands=commands.split(b'\n',1);cmd=json.loads(line)
                    if cmd.get('op')=='quit':stopping.set()
                    elif cmd.get('op')=='recalibrate':emit(dict(type='recalibrate',message='三算法重新静置初始化，Yaw 归零'))
                    elif cmd.get('op')=='marker':
                        emit(dict(type='marker',phase=str(cmd.get('phase',''))[:80],
                                  message=str(cmd.get('message',''))[:300],device_time_ms=timing.last_stamp,
                                  elapsed_s=timing.unwrapped_ms*.001,receive_monotonic_ns=time.monotonic_ns()))
            if stopping.is_set():break
            try:received,data=chunks.get(timeout=.02)
            except queue.Empty:data=None
            if data:
                queue_lag=(time.monotonic_ns()-received)/1e6
                maximum_queue_lag=max(maximum_queue_lag,queue_lag)
                emit(dict(type='raw',receive_monotonic_ns=received,data_b64=base64.b64encode(data).decode('ascii')))
                for s in parser.feed(data):
                    last_valid=time.monotonic()
                    event=s.as_dict();event.update(type='measurement',receive_monotonic_ns=received,
                                                  source_queue_lag_ms=queue_lag)
                    event.update(timing.observe(s.device_time_ms,received));emit(event)
            now=time.monotonic()
            if now-last_status>=1:
                emit(dict(type='status',stats=parser.stats.copy(),uptime_s=now-start,
                          last_sample_age_s=now-last_valid,missing_samples=timing.missing,
                          reader_queue_peak_chunks=peak[0],source_queue_lag_max_ms=maximum_queue_lag))
                last_status=now
            if now-last_valid>4:raise RuntimeError('4 秒内无有效 HI91 数据：'+str(parser.stats))
        if reader_errors:raise RuntimeError(reader_errors[0])
    finally:
        stopping.set();worker.join(timeout=1);port.close()
    emit(dict(type='summary',stats=parser.stats,duration_s=time.monotonic()-start,
              missing_samples=timing.missing,clock_resets=timing.resets,duplicates=timing.duplicates,
              irregular_intervals=timing.irregular,receive_lag_max_ms=timing.maximum_lag_ms,
              source_queue_lag_max_ms=maximum_queue_lag,reader_queue_peak_chunks=peak[0],
              device_commands_sent=0,algorithm_location='PC'))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--device',default=DEFAULT_DEVICE)
    p.add_argument('--baud',type=int,default=DEFAULT_BAUD);p.add_argument('--duration',type=float,default=0.)
    p.add_argument('--stdio-control',action='store_true');args=p.parse_args()
    try:run(args)
    except BrokenPipeError:pass
    except Exception as exc:emit(dict(type='error',message=f'{type(exc).__name__}: {exc}'));raise SystemExit(1)


if __name__=='__main__':main()
