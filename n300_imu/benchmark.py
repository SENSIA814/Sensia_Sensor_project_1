"""Repeatable 500 Hz tests with independent SciPy attitude ground truth.

Run: OPENBLAS_NUM_THREADS=1 python3 -m n300_imu.benchmark
Real IMU logs have no external orientation truth and are analyzed separately.
"""

import argparse
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation

from .comparison import AhrsEKF, SuhIKF, NAMES, LABELS
from .eskf import AttitudeESKF, rotation, rpy_degrees
from .protocol import GRAVITY

CASES = ("bias_step", "translation", "rotation", "mixed", "constant_norm", "slow_force")


def trajectory(case, seed):
    rng = np.random.default_rng(seed)
    dt = .002
    t = np.arange(0., 60. if case=="bias_step" else 30., dt)
    u = np.maximum(t-4, 0)
    angles = np.zeros((len(t),3))  # Intrinsic Z-X-Y, independently from SciPy.
    if case in ("rotation", "mixed"):
        angles = np.column_stack([45*np.sin(.25*u), 20*np.sin(.6*u), 25*np.sin(.4*u)])
    truth = Rotation.from_euler("ZXY", angles, degrees=True)
    gyro = np.zeros((len(t),3))
    gyro[1:] = (truth[:-1].inv()*truth[1:]).as_rotvec()/dt
    acc = truth.inv().apply(np.tile([0,0,GRAVITY], (len(t),1)))
    if case in ("translation", "mixed"):
        for start,end,axis,value in ((5,7,0,3.), (7,9,0,-3.), (12,14,1,4.),
                                     (14,16,1,-4.), (20,22,2,2.), (22,24,2,-2.)):
            acc[(t>=start)&(t<end),axis] += value
    if case in ("constant_norm", "slow_force"):
        angle = np.where((t>=5)&(t<20),15.,0.) if case=="constant_norm" else np.clip((t-5)/12,0,1)*15
        acc[:,0] = GRAVITY*np.sin(np.radians(angle))
        acc[:,2] = GRAVITY*np.cos(np.radians(angle))
    bias = np.tile(np.radians([.05,-.07,.04]), (len(t),1))
    if case=="bias_step":bias[t>=5] += np.radians([.25,-.2,.12])
    gyro += bias + rng.normal(size=gyro.shape)*np.radians([.13,.32,.13])
    acc += rng.normal(0,.015,size=acc.shape)
    return t, truth, acc, gyro, bias


def run_case(case, seed):
    t, truth, acc, gyro, bias = trajectory(case,seed)
    dt=.002; first=1000
    base=AttitudeESKF()
    base.initialize(acc[:first].mean(0),gyro[:first].mean(0),gyro[:first].std(0)/np.sqrt(first))
    filters=dict(eskf=base,ahrs=AhrsEKF(base),suh=SuhIKF(base))
    count=len(t)-first
    errors=np.zeros((count,3));yaw=np.zeros_like(errors)
    estimates=np.zeros((count,3,3));costs=np.zeros((count,3));used=np.zeros((count,3),dtype=bool)
    truth_up=truth.inv().apply(np.tile([0.,0.,1.],(len(t),1)))
    truth_yaw=truth.as_euler("ZXY",degrees=True)[:,0]
    trace=[]
    for k,i in enumerate(range(first,len(t))):
        for j,(name,f) in enumerate(filters.items()):
            start=time.perf_counter_ns()
            if name=="eskf":f.predict(gyro[i],dt);f.correct_acc(acc[i])
            else:f.update(gyro[i],acc[i],dt)
            costs[k,j]=(time.perf_counter_ns()-start)/1000
            up=rotation(f.q).T@np.array([0.,0.,1.])
            errors[k,j]=np.degrees(np.arccos(np.clip(up@truth_up[i],-1,1)))
            yaw[k,j]=(rpy_degrees(f.q)[2]-truth_yaw[i]+180)%360-180
            estimates[k,j]=np.degrees(f.bias)
            used[k,j]=f.acc_used
        if i%10==0:trace.append([t[i],*errors[k],*yaw[k],*estimates[k].ravel()])
    tt=t[first:];dynamic=tt>=5;tail=tt>=tt[-1]-5
    metrics={}
    for j,name in enumerate(NAMES):
        metrics[name]=dict(tilt_rmse_deg=float(np.sqrt(np.mean(errors[dynamic,j]**2))),
                          tilt_p95_deg=float(np.percentile(errors[dynamic,j],95)),
                          tilt_max_deg=float(errors[dynamic,j].max()),
                          final5s_tilt_mean_deg=float(errors[tail,j].mean()),
                          yaw_error_end_deg=float(yaw[-1,j]),
                          yaw_error_change_deg=float(yaw[-1,j]-yaw[0,j]),
                          bias_error_final5s_deg_s=(estimates[tail,j]-np.degrees(bias[first:][tail])).mean(0).tolist(),
                          bias_rmse_deg_s=np.sqrt(np.mean((estimates[:,j]-np.degrees(bias[first:]))**2,axis=0)).tolist(),
                          acc_accept_fraction=float(used[:,j].mean()),
                          update_mean_us=float(costs[:,j].mean()),update_p99_us=float(np.percentile(costs[:,j],99)))
    return dict(case=case,seed=seed,rate_hz=500,full_rate_samples=count,metrics=metrics),np.array(trace)


def plot(results, traces, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors=("#087fbc","#d68500","#8e58bc")
    fig,axs=plt.subplots(3,2,figsize=(13,10),constrained_layout=True)
    for ax,case in zip(axs.flat,CASES):
        data=traces[case]
        for j,(label,color) in enumerate(zip(LABELS,colors)):
            ax.plot(data[:,0],data[:,1+j],label=label,color=color,lw=1.2)
        ax.set_title(case.replace("_"," "));ax.set_xlabel("Time (s)");ax.set_ylabel("Tilt error vs truth (deg)")
        ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle("500 Hz synthetic comparison | seed 11 shown | all metrics use full-rate samples",fontsize=13)
    fig.savefig(path/"synthetic_tilt.png",dpi=150);plt.close(fig)
    d=traces['bias_step'];fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True,constrained_layout=True)
    for axis,ax in enumerate(axs):
        for j,(label,color) in enumerate(zip(LABELS,colors)):
            ax.plot(d[:,0],d[:,7+j*3+axis],label=label,color=color)
        b0=[.05,-.07,.04][axis];step=[.25,-.2,.12][axis]
        ax.plot(d[:,0],np.where(d[:,0]<5,b0,b0+step),'k--',label='True bias')
        ax.set_ylabel(f"{'XYZ'[axis]} bias (deg/s)");ax.grid(alpha=.2);ax.legend(fontsize=8)
    axs[-1].set_xlabel("Time (s)");fig.suptitle("Known gyro bias step: convergence and unobservable vertical bias")
    fig.savefig(path/"synthetic_bias.png",dpi=150);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",default="diagnostics/n300_imu/500hz/benchmark")
    p.add_argument("--seeds",type=int,nargs="+",default=[11,29,47]);args=p.parse_args()
    path=Path(args.output);path.mkdir(parents=True,exist_ok=True)
    results=[];traces={}
    for case in CASES:
        for seed in args.seeds:
            result,trace=run_case(case,seed);results.append(result)
            if seed==args.seeds[0]:traces[case]=trace
            print(json.dumps(dict(case=case,seed=seed,tilt_rmse_deg={n:round(result['metrics'][n]['tilt_rmse_deg'],4) for n in NAMES})),flush=True)
            (path/"results.json").write_text(json.dumps(results,indent=2))
    np.savez_compressed(path/"traces_50hz.npz",**traces)
    plot(results,traces,path)


if __name__=="__main__":main()
