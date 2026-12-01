"""Fetch a bounded progress snapshot of an existing test; never controls services."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
from d457_camera.transport import ssh_args


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',default='endurance_native')
    args=parser.parse_args()
    if not args.run.replace('_','').isalnum():parser.error('Invalid run name')
    target=Path(__file__).resolve().parents[1]/'diagnostics/s600_sensors/stress'/args.run
    report=json.loads(subprocess.check_output(ssh_args()+['cat '+shlex.quote('/tmp/s600_stress_'+args.run+'/report.json')],timeout=15))
    target.mkdir(parents=True,exist_ok=True);temp=target/'board_latest.tmp'
    temp.write_text(json.dumps(report,indent=2));temp.replace(target/'board_latest.json')
    gui_path=target/'gui/report.json';gui=json.loads(gui_path.read_text()) if gui_path.exists() else {}
    probes=report['probes'];streams={k:s for p in probes.values() for k,s in p.get('streams',{}).items()}
    changes={k:v for p in probes.values() for k,v in p.get('quality_counter_deltas',{}).items() if v}
    failures={k:[x for x,s in p.get('streams',{}).items() if s['arrival_stalls'] or s['stamp_backwards']]
              for k,p in probes.items() if p.get('passed') is False}
    latest=report['samples'][-1]
    summary=dict(started_at=report['started_at'],seconds=round(min(p.get('duration_s',0) for p in probes.values()),1),
        board_complete=report['complete'],passed_so_far=all(p.get('passed') for p in probes.values()) and not report['events'],
        failures=failures,raw_messages=sum(s['count'] for s in streams.values()),
        raw_stalls=sum(s['arrival_stalls'] for s in streams.values()),quality_changes=changes,service_events=report['events'],
        gui_seconds=round(gui.get('duration_s',0),1),gui_complete=gui.get('complete'),gui_events=len(gui.get('events',[])),
        gui_stalls=sum(s['arrival_stalls'] for s in gui.get('streams',{}).values()),
        gui_max_gap_s=round(max((s['max_arrival_gap_s'] for s in gui.get('streams',{}).values()),default=0),3),
        cpu_pct=round(latest['cpu_pct'] or 0,1),memory_gib=round(latest['used_memory_gib'],2),
        temperature_c=latest['max_temperature_c'])
    (target/'progress.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,ensure_ascii=False))


if __name__=='__main__':main()
