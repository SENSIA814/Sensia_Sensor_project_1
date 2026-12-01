"""Numerical parity and CPU timing on identical deterministic ESKF inputs."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from n300_imu.eskf import AttitudeESKF
from n300_imu.native_eskf import NativeAttitudeESKF


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    rng=np.random.default_rng(20261201)
    gyro=rng.normal(0,.02,(4000,3));acc=rng.normal(0,.02,(4000,3))+[.3,-.4,9.79]
    acc[::37,0]+=7
    output={};states={}
    for name,cls in (('numpy',AttitudeESKF),('eigen',NativeAttitudeESKF)):
        f=cls();f.initialize([.3,-.4,9.79],[.001,-.002,.0001]);start=time.process_time();latency=[];used=0
        for g,a in zip(gyro,acc):
            began=time.perf_counter();f.predict(g,.002);f.correct_acc(a);latency.append(time.perf_counter()-began);used+=f.acc_used
        output[name]=dict(cpu_seconds=time.process_time()-start,mean_step_us=1e6*np.mean(latency),p99_step_us=1e6*np.percentile(latency,99),accepted=used,backend=getattr(f,'backend','numpy'))
        states[name]=f
    diffs={key:float(np.max(np.abs(getattr(states['numpy'],key)-getattr(states['eigen'],key)))) for key in ('q','bias','P')}
    output['max_abs_difference']=diffs
    output['passed']=max(diffs.values())<2e-11 and output['numpy']['accepted']==output['eigen']['accepted'] and output['eigen']['backend']=='eigen-fp64'
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(output,indent=2));print(json.dumps(output))
    if not output['passed']:raise SystemExit(1)


if __name__=='__main__':main()
