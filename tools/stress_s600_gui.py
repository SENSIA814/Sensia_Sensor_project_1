"""Exercise the actual Qt preview at all-stream load; never controls capture services."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time
from PyQt5 import QtCore,QtWidgets
from d457_camera.app import STYLE
from d457_camera.preview_policy import preview_streams
from realsense_multi.app import Window
from s600_sensors.continuity import Continuity


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=1800)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--quit',action='store_true')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    app=QtWidgets.QApplication(sys.argv);app.setStyle('Fusion');app.setStyleSheet(STYLE)
    window=Window(argparse.Namespace(host='192.168.1.135',user='sunrise',screenshot=None,quit_after=0))
    window.setWindowTitle('S600 传感器工作台 · 全流连续压力测试');window.show()
    start=None;warm=time.monotonic();last_save=0;last_screen=0;last_tick=warm;stats={};previous={};saved_modes={};events=[];done=False
    started_at=datetime.now().astimezone().isoformat();encoders={};state_latest={}

    def record(key,received,stamp=None):
        if previous.get(key)==received:return
        previous[key]=received
        if start is not None and received>=start:stats.setdefault(key,Continuity(2.)).observe(received,stamp)

    def tick():
        nonlocal start,last_save,done,last_tick
        if done:return
        now=time.monotonic()
        tick_gap=now-last_tick;last_tick=now
        stale=[]
        try:
            ready=len(window.panes)==5 and window.sensors.fresh('n300','sample') and window.sensors.fresh('mid360','points')
            for alias,pane in window.panes.items():
                if alias not in saved_modes:
                    saved_modes[alias]=pane.preview_mode;pane.preview_mode=lambda:'all'
                    pane.update_preview()
                worker=pane.worker
                if not worker or not worker.isRunning():
                    ready=False
                    if start is not None:raise RuntimeError(alias+' preview worker stopped: '+(worker.error if worker else 'no worker'))
                    continue
                if pane.state.get('preview',{}).get('mode')!='all':
                    ready=False
                    if start is None:pane.update_preview()
                for suffix in preview_streams('all',pane.camera['capabilities']):
                    topic=pane.prefix+suffix
                    if suffix.endswith(('image_raw','image_rect_raw')):row=pane.images.get(topic)
                    elif suffix.endswith('/points'):row=pane.cloud
                    else:continue
                    if row is None or now-row[2]>2:
                        ready=False;stale.append(dict(topic=topic,age=None if row is None else now-row[2]))
                    if row is not None:record(topic,row[2],row[0].get('stamp'))
                record(alias+'/connection',worker.last_packet)
                encoders[alias]=pane.state.get('preview',{}).get('encoder',{})
                encoders[alias]['video']=pane.state.get('preview',{}).get('video',{})
                encoders[alias]['pc_video_error']=worker.video_error
                encoders[alias]['transport_reconnects']=worker.connection.reconnects
                state_latest[alias]=pane.state
            for sensor,key in (('n300','sample'),('mid360','points')):
                if not window.sensors.fresh(sensor,key):
                    ready=False
                    monitor=window.sensors
                    connection=monitor.worker.connection if monitor.worker else None
                    stale.append(dict(sensor=sensor,rate=monitor.state.get(sensor+'_rates',{}).get(key),
                        ui_age=now-monitor.last_receive,backlog=monitor.state.get('relative_backlog_s'),
                        receive_age=None if connection is None else now-connection.last_packet,
                        online=bool(connection and connection.online)))
            record('sensors/connection',window.sensors.last_receive)
            if start is None:
                if ready and now-warm>15:start=now;last_save=0
                elif now-warm>70:raise TimeoutError('All-stream preview did not become ready')
                return
            for tracker in stats.values():tracker.check(now)
            if not ready and len(events)<50:
                if not events or now-events[-1].get('at',0)>2:
                    events.append(dict(at=now,error='Preview data stale',details=stale,tick_gap_s=tick_gap))
            if now-last_save>=10 or now-start>=args.seconds:
                write(now,now-start>=args.seconds);last_save=now
            if now-start>=args.seconds:finish()
        except Exception as exc:
            events.append(dict(at=now,error=str(exc)));write(now,False);finish()

    def write(now,complete):
        nonlocal last_screen
        metrics={k:t.snapshot(now) for k,t in stats.items()}
        report=dict(started_at=started_at,duration_s=0 if start is None else now-start,requested_seconds=args.seconds,
                    complete=complete,passed=complete and not events and all(v['count'] and not v['arrival_stalls'] for v in metrics.values()),
                    streams=metrics,events=events,encoders=encoders,camera_states=state_latest,sensors=window.sensors.state)
        path=args.output/'report.json';tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(path)
        print(json.dumps(dict(duration_s=report['duration_s'],complete=complete,events=len(events),stalls=sum(v['arrival_stalls'] for v in metrics.values()))),flush=True)
        if complete or now-last_screen>=60:
            window.grab().save(str(args.output/'latest.png'));last_screen=now

    def finish():
        nonlocal done
        done=True;timer.stop()
        for alias,method in saved_modes.items():window.panes[alias].preview_mode=method
        window.update_preview_selection();window.setWindowTitle('S600 传感器工作台 · 压力测试已结束')
        if args.quit:window.close()

    timer=QtCore.QTimer();timer.timeout.connect(tick);timer.start(100)
    app.exec_()


if __name__=='__main__':main()
