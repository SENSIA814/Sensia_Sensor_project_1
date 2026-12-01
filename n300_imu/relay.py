"""Separate PC filter process so GUI rendering cannot contend for its GIL."""

import argparse
import json
import os
from pathlib import Path
import select
import signal
import sys
import time

from .stream import DEFAULT_BAUD, DEFAULT_DEVICE, emit
from .transport import Transport
from .recording import Recorder


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--host',default='192.168.1.135')
    p.add_argument('--user',default='sunrise');p.add_argument('--device',default=DEFAULT_DEVICE)
    p.add_argument('--baud',type=int,default=DEFAULT_BAUD);p.add_argument('--local',action='store_true')
    args=p.parse_args();transport=Transport(args.host,args.user,args.device,args.baud,args.local)
    stopping=False;quitting=None;commands=b'';rec=None
    latest=None;unseen=0;last_display=time.monotonic()
    def display_sample():
        nonlocal unseen,last_display
        if unseen:
            view=dict(latest,ui_sample_count=unseen)
            view.pop('frame_hex',None)
            view['algorithms']={name:{k:v for k,v in result.items() if k in ('rpy_deg','bias_rad_s','error')}
                                for name,result in view.get('algorithms',{}).items()}
            emit(view);unseen=0;last_display=time.monotonic()
    def stop(*_):
        nonlocal stopping
        stopping=True
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    try:
        transport.connect()
        rec=Recorder(Path(__file__).resolve().parent.parent/'diagnostics/n300_imu/runs')
        emit(dict(type='recording',path=str(rec.path.resolve())))
        while not transport.eof:
            if stopping and quitting is None:
                transport.send(dict(op='quit'));quitting=time.monotonic()
            if select.select([sys.stdin.fileno()],[],[],0)[0]:
                part=os.read(sys.stdin.fileno(),4096)
                if not part:stopping=True
                commands+=part
                if len(commands)>8192:raise RuntimeError('Control input too long')
                while b'\n' in commands:
                    line,commands=commands.split(b'\n',1);command=json.loads(line)
                    transport.send(command)
                    if command.get('op')=='quit':quitting=time.monotonic()
            for event in transport.poll(.02):
                rec.write(event)  # Full-rate recording is independent of GUI work.
                if event['type']=='sample':latest=event;unseen+=1
                elif event['type']!='raw':display_sample();emit(event)
            if time.monotonic()-last_display>=.05:display_sample()
            if quitting and time.monotonic()-quitting>5:raise RuntimeError('Acquisition stop acknowledgement timed out')
    except BrokenPipeError:pass
    except Exception as exc:emit(dict(type='error',message=f'{type(exc).__name__}: {exc}'))
    finally:
        transport.close()
        if rec:rec.close()


if __name__=='__main__':main()
