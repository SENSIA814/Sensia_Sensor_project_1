"""Bounded read-only stress probes; each camera has its own ROS process."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from .continuity import Continuity

ALIASES=('head_d457','chest_d430','chassis_d457','left_wrist_rgb','right_wrist_rgb')
UNITS=['realsense-camera@'+a+'.service' for a in ALIASES[:3]]+[
    'uvc-camera@'+a+'.service' for a in ALIASES[3:]]+['n300-imu.service','mid360-lidar.service','s600-camera-watchdog.service']


def save(path,data):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(data,ensure_ascii=False,indent=2));temp.replace(path)


def services():
    raw=subprocess.check_output(['systemctl','show',*UNITS,'-p','Id','-p','MainPID','-p','NRestarts','-p','ActiveState'],text=True)
    return {x['Id']:x for x in (dict(line.split('=',1) for line in block.splitlines() if '=' in line)
                              for block in raw.strip().split('\n\n')) if 'Id' in x}


def diagnostics(msg):
    rows=[]
    for s in msg.status:
        values={}
        for v in s.values:
            try:values[v.key]=json.loads(v.value)
            except ValueError:values[v.key]=v.value
        level=ord(s.level) if isinstance(s.level,(bytes,str)) else int(s.level)
        rows.append(dict(name=s.name,level=level,message=s.message,values=values))
    return rows


def quality_deltas(before,after):
    keys={'queue_drops','stale_drops','missing_input_samples','missing_samples','invalid_packets',
          'socket_drops','time_drops','timestamp_reversals','counter_discontinuities','timestamp_resets','time_resets','crc_errors'}
    def collect(rows):
        result={}
        def visit(prefix,value):
            for key,item in value.items():
                if isinstance(item,dict):visit(prefix+key+'.',item)
                elif key in keys and isinstance(item,(int,float)):result[prefix+key]=item
        for topic,statuses in rows.items():
            for status in statuses:visit(topic+'/'+status['name']+'/',status['values'])
        return result
    first,last=collect(before),collect(after)
    return {key:value-first[key] for key,value in last.items() if key in first}


def probe(args):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from .client import N300Client,Mid360Client
    from realsense_multi.client import CameraClient
    from realsense_multi.config import camera_paths
    rclpy.init();executor=SingleThreadedExecutor();nodes=[]
    specs={};trackers={};latest={};last_received={};health={};baseline={}
    start=None;stop=False;health_errors=[];quality_events=[];last_quality={}
    def stopped(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGTERM,stopped);signal.signal(signal.SIGINT,stopped)
    if args.probe=='sensors':
        nodes=[N300Client(),Mid360Client()]
        for name,hz in (('imu_raw',500),('imu',500),('raw',500),('sample',50)):
            specs['n300/'+name]=(.1,hz)
        specs.update({'mid360/points':(.5,10),'mid360/imu':(.1,200)})
    else:
        streams=('color/image_raw','depth/image_rect_raw','infra1/image_rect_raw','infra2/image_rect_raw',
                 'aligned_depth_to_color/image_raw','depth/color/points','gyro/sample','accel/sample','imu')
        node=CameraClient(args.probe,streams=streams);nodes=[node]
        caps=node.camera['capabilities']
        state_path=camera_paths(node.camera)['status']
        active=json.loads(state_path.read_text()).get('active_config',{}) if state_path.exists() else {}
        for key,suffix,hz in (('color','color/image_raw',60),('depth','depth/image_rect_raw',30),
            ('infra1','infra1/image_rect_raw',30),('infra2','infra2/image_rect_raw',30),
            ('gyro','gyro/sample',200),('accel','accel/sample',100)):
            if caps.get(key) and active.get('enable_'+key,True):specs[args.probe+'/'+suffix]=(.5,hz)
        if caps.get('depth'):
            specs[args.probe+'/depth/color/points']=(.5,30)
        if caps.get('depth') and caps.get('color') and active.get('align_depth.enable',True):
            specs[args.probe+'/aligned_depth_to_color/image_raw']=(.5,30)
        if caps.get('gyro') and caps.get('accel') and active.get('unite_imu_method',2):
            specs[args.probe+'/imu']=(.5,200)
    trackers={k:Continuity(*v) for k,v in specs.items()}
    required_health=('n300/diagnostics','n300/filter_diagnostics','mid360/diagnostics') if args.probe=='sensors' else (args.probe+'/diagnostics',)
    for node in nodes:
        prefix=('n300' if isinstance(node,N300Client) else 'mid360') if args.probe=='sensors' else args.probe
        original=node._receive
        def receive(key,msg,original=original,prefix=prefix):
            original(key,msg);now=time.monotonic();name=prefix+'/'+key;last_received[name]=now
            if key.endswith('diagnostics'):
                rows=diagnostics(msg);health[name]=rows
                if start is not None:
                    for counter,value in quality_deltas(baseline,health).items():
                        if value!=last_quality.get(counter,0) and len(quality_events)<50:
                            quality_events.append(dict(at=now,counter=counter,delta=value))
                        last_quality[counter]=value
                if start is not None and any(r['level']>=2 for r in rows) and len(health_errors)<30:
                    health_errors.append(dict(at=now,topic=name,rows=rows))
            if start is not None and name in trackers:
                if hasattr(msg,'header'):stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
                elif name=='n300/raw':stamp=json.loads(msg.data)['stamp_ns']/1e9
                elif name=='n300/sample':stamp=json.loads(msg.data)['stamp_ns']/1e9
                else:stamp=None
                trackers[name].observe(now,stamp)
        node._receive=receive;executor.add_node(node)
    report={};warm=time.monotonic();last_save=0.
    try:
        while not stop:
            executor.spin_once(timeout_sec=.005);now=time.monotonic()
            if start is None:
                missing=[k for k in specs if now-last_received.get(k,-1e9)>.5]
                missing.extend(k for k in required_health if now-last_received.get(k,-1e9)>3)
                if now-warm>=10 and not missing:
                    start=now;baseline=json.loads(json.dumps(health));last_save=0.
                elif now-warm>45:raise RuntimeError('Warmup missing: '+str(missing))
                else:continue
            for tracker in trackers.values():tracker.check(now)
            if now-last_save>=10 or now-start>=args.seconds:
                stats={k:t.snapshot(now) for k,t in trackers.items()}
                deltas=quality_deltas(baseline,health)
                diagnostic_age={k:now-last_received.get(k,-1e9) for k in required_health}
                passed=(all(v['count']>0 and not v['arrival_stalls'] and not v['stamp_backwards']
                            and v['max_source_gap_s']<=v['timeout_s'] for v in stats.values())
                        and all(age<=3 for age in diagnostic_age.values()) and not health_errors and not any(deltas.values()))
                report=dict(probe=args.probe,pid=os.getpid(),duration_s=now-start,complete=now-start>=args.seconds,
                            passed=passed,streams=stats,diagnostics_before=baseline,diagnostics_after=health,
                            health_errors=health_errors,quality_counter_deltas=deltas,quality_events=quality_events,
                            diagnostic_age_s=diagnostic_age,started_monotonic=start)
                save(args.output,report);last_save=now
            if now-start>=args.seconds:break
    except Exception as exc:
        report.update(passed=False,complete=False,error=str(exc));save(args.output,report);raise
    finally:
        executor.shutdown()
        for node in nodes:node.destroy_node()
        rclpy.shutdown()
    return 0 if report.get('passed') and report.get('complete') else 1


def orchestrate(args):
    args.output.mkdir(parents=True,exist_ok=True)
    initial=services();stop=False;children={};logs=[];samples=[];events=[]
    for unit,info in initial.items():
        if info['ActiveState']!='active':events.append(dict(unit=unit,error='Service not active before test',state=info))
    def stopped(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGTERM,stopped);signal.signal(signal.SIGINT,stopped)
    begin=time.monotonic();started=datetime.now().astimezone().isoformat();last_cpu=None;last_loopback=None
    try:
        for name in (*ALIASES,'sensors'):
            log=(args.output/(name+'.log')).open('w');logs.append(log)
            children[name]=subprocess.Popen([sys.executable,'-m','s600_sensors.stress','--probe',name,'--seconds',str(args.seconds),
                                            '--output',str(args.output/(name+'.json'))],stdout=log,stderr=log)
        while not stop:
            now=time.monotonic();status=services()
            for unit,info in status.items():
                if info!=initial[unit] and not any(e.get('unit')==unit for e in events):events.append(dict(unit=unit,before=initial[unit],after=info,elapsed=now-begin))
            cpu=list(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9]));busy=None
            cpu_parts=None
            if last_cpu:
                delta=[a-b for a,b in zip(cpu,last_cpu)];busy=100*(sum(delta)-delta[3]-delta[4])/sum(delta)
                cpu_parts=dict(zip(('user','nice','system','idle','iowait','irq','softirq','steal'),[100*x/sum(delta) for x in delta]))
            last_cpu=cpu
            loopback=int(next(line for line in Path('/proc/net/dev').read_text().splitlines() if line.strip().startswith('lo:')).split(':')[1].split()[0])
            loopback_rate=None if last_loopback is None else (loopback-last_loopback[1])/(now-last_loopback[0])/1e6
            last_loopback=(now,loopback)
            mem={k:int(v.split()[0]) for k,v in (line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())}
            temps=[float(p.read_text())/1000 for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')]
            progress={}
            for name,p in children.items():
                path=args.output/(name+'.json')
                progress[name]=json.loads(path.read_text()) if path.exists() else {}
                if p.poll() is not None and not progress[name].get('complete'):
                    events.append(dict(probe=name,error='Probe exited before completion',returncode=p.returncode));stop=True
            row=dict(elapsed_s=now-begin,cpu_pct=busy,used_memory_gib=(mem['MemTotal']-mem['MemAvailable'])/1024**2,
                     available_memory_gib=mem['MemAvailable']/1024**2,max_temperature_c=max(temps),
                     cpu_parts_pct=cpu_parts,loopback_mb_s=loopback_rate,
                     probes={k:{'duration_s':v.get('duration_s',0),'passed':v.get('passed'),'complete':v.get('complete')} for k,v in progress.items()})
            samples.append(row)
            report=dict(started_at=started,pid=os.getpid(),requested_seconds=args.seconds,complete=all(p.poll() is not None for p in children.values()),
                        passed=not events and all(v.get('passed') and v.get('complete') for v in progress.values()),
                        events=events,service_before=initial,service_after=status,samples=samples,probes=progress)
            save(args.output/'report.json',report)
            if len(samples)%6==0:print(json.dumps(row),flush=True)
            if report['complete'] or stop:break
            if now-begin>args.seconds+100:events.append(dict(error='Probe deadline exceeded'));stop=True
            time.sleep(5)
    finally:
        for p in children.values():
            if p.poll() is None:p.terminate()
        for p in children.values():
            try:p.wait(timeout=10)
            except subprocess.TimeoutExpired:p.kill();p.wait()
        for log in logs:log.close()
    report.update(events=events,passed=report['passed'] and not events)
    save(args.output/'report.json',report)
    return 0 if report['passed'] else 1


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=1800)
    parser.add_argument('--probe',choices=(*ALIASES,'sensors'));parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if not 10<=args.seconds<=7200:parser.error('seconds must be in 10..7200')
    return probe(args) if args.probe else orchestrate(args)


if __name__=='__main__':raise SystemExit(main())
