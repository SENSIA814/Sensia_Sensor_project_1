"""Read-only Linux resource sampling over the existing authenticated S600 SSH."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess

from d457_camera.transport import ssh_args


REMOTE = r'''
import json, os, sys, time, statistics, subprocess
from pathlib import Path
from datetime import datetime
from zoneinfo import ZoneInfo

seconds, interval, label = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3]
units = ['n300-imu.service', 'mid360-lidar.service'] + [
    'realsense-camera@'+x+'.service' for x in ['head_d457','chest_d430','chassis_d457']
] + ['uvc-camera@'+x+'.service' for x in ['left_wrist_rgb','right_wrist_rgb']]
ticks = os.sysconf('SC_CLK_TCK')
page_kib = os.sysconf('SC_PAGE_SIZE') / 1024
names = {}

def read(path, default=''):
    try: return Path(path).read_text().strip()
    except OSError: return default

def services():
    output = subprocess.check_output(['systemctl','show',*units,'-p','Id','-p','MainPID',
        '-p','ControlGroup','-p','ActiveState','-p','SubState','-p','NRestarts'], text=True)
    result = {}
    for block in output.strip().split('\n\n'):
        values = dict(line.split('=',1) for line in block.splitlines() if '=' in line)
        if 'Id' in values: result[values['Id']] = values
    return result

initial_services = services()

def snapshot():
    now = time.monotonic()
    cpus = {}
    for line in read('/proc/stat').splitlines():
        parts = line.split()
        if parts and parts[0].startswith('cpu'):
            cpus[parts[0]] = list(map(int, parts[1:9]))
    mem = {k:int(v.split()[0]) for k,v in
        (line.split(':',1) for line in read('/proc/meminfo').splitlines())}
    procs = {}
    for directory in Path('/proc').glob('[0-9]*'):
        try:
            stat = (directory/'stat').read_text()
            end = stat.rfind(')')
            fields = stat[end+2:].split()
            key = directory.name + ':' + fields[19]
            if key not in names:
                comm = stat[stat.find('(')+1:end]
                args = (directory/'cmdline').read_bytes().replace(bytes([0]),b' ').decode(errors='replace')
                relevant = any(x in args for x in ('d457_camera','realsense','uvc_camera','n300_imu','mid360_lidar','s600_sensors'))
                groups = read(directory/'cgroup').splitlines()
                unit = next((u for u,cfg in initial_services.items()
                    if any(line.split(':',2)[-1] == cfg['ControlGroup'] for line in groups)), None)
                names[key] = {'pid':int(directory.name), 'name':comm,
                    'command':args[:450] if relevant else comm, 'service':unit}
            procs[key] = {'ticks':int(fields[11])+int(fields[12]),
                'rss_mib':int(fields[21])*page_kib/1024, 'threads':int(fields[17]),
                'state':fields[0], 'ppid':int(fields[1])}
        except (OSError, ValueError, IndexError): pass
    nets = {}
    for line in read('/proc/net/dev').splitlines()[2:]:
        name, values = line.split(':',1)
        fields = list(map(int,values.split()))
        nets[name.strip()] = {'rx_bytes':fields[0], 'rx_errors':fields[2], 'rx_drops':fields[3],
                             'tx_bytes':fields[8], 'tx_errors':fields[10], 'tx_drops':fields[11]}
    thermals = {read(p/'type',p.name):float(read(p/'temp'))/1000
                for p in Path('/sys/class/thermal').glob('thermal_zone*') if read(p/'temp')}
    freq = {p.name:float(read(p/'scaling_cur_freq'))/1000
            for p in Path('/sys/devices/system/cpu/cpufreq').glob('policy*') if read(p/'scaling_cur_freq')}
    bpu = {p.parent.name:read(p) for p in Path('/sys/devices/system/bpu').glob('bpu[0-9]/ratio')}
    cgroups = {}
    for unit, config in initial_services.items():
        root = Path('/sys/fs/cgroup') / config['ControlGroup'].lstrip('/')
        cpu = dict(line.split() for line in read(root/'cpu.stat').splitlines())
        memory = read(root/'memory.current')
        if not memory:
            memory = read(Path('/sys/fs/cgroup/memory') / config['ControlGroup'].lstrip('/') / 'memory.usage_in_bytes')
        cgroups[unit] = {'cpu_usec':int(cpu['usage_usec']) if 'usage_usec' in cpu else None,
                        'memory_mib':int(memory)/1024**2 if memory.isdigit() else None}
    vm = dict(line.split() for line in read('/proc/vmstat').splitlines())
    return {'monotonic':now, 'cpu':cpus,'mem_kib':mem,'processes':procs,'network':nets,
        'load':list(map(float,read('/proc/loadavg').split()[:3])), 'temperature_c':thermals,
        'frequency_mhz':freq,'bpu_ratio':bpu,'services':cgroups,
        'pressure':{x:read('/proc/pressure/'+x) for x in ['cpu','memory','io']},
        'swap_in_pages':int(vm.get('pswpin',0)), 'swap_out_pages':int(vm.get('pswpout',0))}

def stats(values):
    values = [v for v in values if v is not None]
    return {'mean':statistics.mean(values),'min':min(values),'max':max(values)} if values else None

started = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='seconds')
samples = [snapshot()]
start = samples[0]['monotonic']
next_at = start+interval
while samples[-1]['monotonic']-start < seconds:
    time.sleep(max(0,next_at-time.monotonic()))
    samples.append(snapshot())
    next_at += interval
    if (len(samples)-1) % max(1,round(15/interval)) == 0:
        print(label+': '+str(round(samples[-1]['monotonic']-start))+' s sampled',file=sys.stderr,flush=True)

elapsed = samples[-1]['monotonic']-start
cpu_series, wait_series, per_cpu = [], [], {}
for previous, current in zip(samples,samples[1:]):
    for name, values in current['cpu'].items():
        old = previous['cpu'].get(name)
        if not old: continue
        delta = [a-b for a,b in zip(values,old)]
        total = sum(delta)
        if total <= 0: continue
        busy = 100*(total-delta[3]-delta[4])/total
        per_cpu.setdefault(name,[]).append(busy)
        if name == 'cpu':
            cpu_series.append(busy)
            wait_series.append(100*delta[4]/total)

process_totals = {}
for previous,current in zip(samples,samples[1:]):
    dt = current['monotonic']-previous['monotonic']
    for key, proc in current['processes'].items():
        entry = process_totals.setdefault(key,dict(names[key],cpu_seconds=0.,peak_cpu_one_core_pct=0.,peak_rss_mib=0.))
        old = previous['processes'].get(key)
        if old:
            duration = max(0,proc['ticks']-old['ticks'])/ticks
            entry['cpu_seconds'] += duration
            entry['peak_cpu_one_core_pct'] = max(entry['peak_cpu_one_core_pct'],100*duration/dt)
        entry['peak_rss_mib'] = max(entry['peak_rss_mib'],proc['rss_mib'])
for entry in process_totals.values():
    entry['mean_cpu_one_core_pct'] = 100*entry['cpu_seconds']/elapsed
top = sorted(process_totals.values(),key=lambda x:x['cpu_seconds'],reverse=True)

service_summary = {}
for unit in units:
    rates = []
    for previous,current in zip(samples,samples[1:]):
        old,new = previous['services'][unit]['cpu_usec'], current['services'][unit]['cpu_usec']
        if old is not None and new is not None and new>=old:
            rates.append((new-old)/1e6/(current['monotonic']-previous['monotonic'])*100)
        else:
            delta = sum(max(0,p['ticks']-previous['processes'][k]['ticks'])
                for k,p in current['processes'].items()
                if names[k].get('service') == unit and k in previous['processes'])
            rates.append(delta/ticks/(current['monotonic']-previous['monotonic'])*100)
    service_summary[unit] = {'cpu_one_core_pct':stats(rates),
        'cgroup_memory_mib':stats([s['services'][unit]['memory_mib'] for s in samples])}

network_summary = {}
for name,last in samples[-1]['network'].items():
    first = samples[0]['network'].get(name)
    if not first: continue
    network_summary[name] = {'rx_mbit_s':(last['rx_bytes']-first['rx_bytes'])*8/elapsed/1e6,
        'tx_mbit_s':(last['tx_bytes']-first['tx_bytes'])*8/elapsed/1e6,
        **{key+'_delta':last[key]-first[key] for key in ['rx_errors','rx_drops','tx_errors','tx_drops']}}

summary = {'label':label,'started_at':started,'seconds':elapsed,'sample_interval_s':interval,
    'model':read('/sys/firmware/devicetree/base/model').replace(chr(0),''),
    'cpu_count':os.cpu_count(),'cpu_busy_pct':stats(cpu_series),'cpu_iowait_pct':stats(wait_series),
    'per_cpu_busy_pct':{k:stats(v) for k,v in per_cpu.items() if k!='cpu'},
    'memory_total_gib':samples[0]['mem_kib']['MemTotal']/1024**2,
    'memory_used_gib':stats([(s['mem_kib']['MemTotal']-s['mem_kib']['MemAvailable'])/1024**2 for s in samples]),
    'memory_available_gib':stats([s['mem_kib']['MemAvailable']/1024**2 for s in samples]),
    'swap_total_mib':samples[0]['mem_kib']['SwapTotal']/1024,
    'swap_io_pages_delta':{x:samples[-1][x]-samples[0][x] for x in ['swap_in_pages','swap_out_pages']},
    'max_temperature_c':stats([max(s['temperature_c'].values()) for s in samples]),
    'thermal_zone_c':{k:stats([s['temperature_c'].get(k) for s in samples]) for k in samples[0]['temperature_c']},
    'frequency_mhz':{k:stats([s['frequency_mhz'].get(k) for s in samples]) for k in samples[0]['frequency_mhz']},
    'bpu_ratio_observed':{k:sorted({s['bpu_ratio'].get(k,'') for s in samples}) for k in samples[0]['bpu_ratio']},
    'load_start':samples[0]['load'],'load_end':samples[-1]['load'],
    'pressure_start':samples[0]['pressure'],'pressure_end':samples[-1]['pressure'],
    'network':network_summary,'services':service_summary,'service_state_before':initial_services,
    'service_state_after':services(),'top_processes':top[:25],
    'preview_processes':[dict(names[k],alive_at_end=k in samples[-1]['processes']) for k in names
         if any(x in names[k]['command'] for x in ('d457_camera.bridge','s600_sensors.bridge'))],
    'cpu_convention':'Overall CPU is 0..100 across all online CPUs; process/service CPU is 100 per fully used core.',
    'memory_convention':'System used = MemTotal - MemAvailable. Per-process RSS may count shared memory more than once.'}
print(json.dumps({'summary':summary,'samples':samples,'process_names':names},ensure_ascii=False))
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=60)
    parser.add_argument('--interval',type=float,default=1)
    parser.add_argument('--label',default='s600')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.seconds < 2 or args.interval < .5 or args.interval > args.seconds:
        parser.error('Require seconds >= 2 and .5 <= interval <= seconds')
    command = 'python3 - '+shlex.join([str(args.seconds),str(args.interval),args.label])
    result = subprocess.run(ssh_args()+[command],input=REMOTE,text=True,stdout=subprocess.PIPE,
                            timeout=args.seconds+30,check=True)
    payload = json.loads(result.stdout)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(payload,ensure_ascii=False,indent=2))
    print(json.dumps(payload['summary'],ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
