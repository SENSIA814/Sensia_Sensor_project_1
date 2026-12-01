"""Replay identical raw HI91 samples through frozen v1.1 and current ESKF.

Real-data yaw change is NOT absolute heading error. The audit separately
measures propagation, gravity-update Euler change, and the physical injected
rotation/bias component about predicted gravity, directly from state changes.
"""

import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import numpy as np

from . import eskf
from .protocol import Parser


REFERENCE = Path(__file__).resolve().parent / 'reference' / 'eskf_before.py'


def reference_module():
    manifest=json.loads(REFERENCE.with_name('manifest.json').read_text())
    if hashlib.sha256(REFERENCE.read_bytes()).hexdigest()!=manifest['sha256']:
        raise RuntimeError('Frozen pre-fix source checksum mismatch')
    spec=importlib.util.spec_from_file_location('n300_imu._yaw_fix_reference',REFERENCE)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def heading(q):
    w,x,y,z=q
    return math.atan2(2*(w*z-x*y),1-2*(x*x+z*z))


def wrap(a):
    return (a+math.pi)%(2*math.pi)-math.pi


def gravity_body(q):
    w,x,y,z=q
    return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])


def audited_estimator(module):
    class Audited(module.AttitudeESKF):
        def clear_audit(self):
            self.predicted_yaw=self.corrected_yaw=self.gravity_twist=self.gravity_bias=0.

        def predict(self,g,dt):
            before=heading(self.q);super().predict(g,dt)
            self.predicted_yaw=wrap(heading(self.q)-before)

        def correct_acc(self,a):
            q0=self.q.copy();b0=self.bias.copy();h0=gravity_body(q0)
            super().correct_acc(a)
            self.corrected_yaw=wrap(heading(self.q)-heading(q0))
            inverse=q0.copy();inverse[1:]*=-1
            relative=eskf.multiply(inverse,self.q)
            if relative[0]<0:relative=-relative
            length=np.linalg.norm(relative[1:])
            delta=relative[1:]*(2*math.atan2(length,relative[0])/length if length>1e-15 else 2.)
            self.gravity_twist=float(h0@delta)
            self.gravity_bias=float(h0@(self.bias-b0))
    estimator=module.Estimator();estimator.filter=Audited();estimator.filter.clear_audit()
    return estimator


def verify(recording,output,windows=()):
    recording=Path(recording);output=Path(output);output.mkdir(parents=True,exist_ok=True)
    old=reference_module();lanes=[audited_estimator(old),audited_estimator(eskf)]
    parser=Parser();digest=hashlib.sha256();stamps=[];times=[];epochs=[];rows=[]
    max_init_q_difference=0.;max_init_bias_difference=0.
    min_eigen=[math.inf,math.inf];max_norm_error=[0.,0.];last_ready=False
    with (recording/'serial.bin').open('rb') as src:
        while chunk:=src.read(65536):
            digest.update(chunk)
            for sample in parser.feed(chunk):
                stamps.append(sample.device_time_ms)
                for e in lanes:e.filter.clear_audit()
                events=[e.update(sample) for e in lanes]
                if events[0] is None or not events[0]['ready']:
                    last_ready=False;continue
                if events[1] is None or not events[1]['ready']:
                    raise AssertionError('Common initialization/clock handling diverged')
                if not last_ready:
                    qa,qb=(e.filter.q for e in lanes)
                    max_init_q_difference=max(max_init_q_difference,float(min(np.linalg.norm(qa-qb),np.linalg.norm(qa+qb))))
                    max_init_bias_difference=max(max_init_bias_difference,float(np.linalg.norm(lanes[0].filter.bias-lanes[1].filter.bias)))
                last_ready=True
                times.append(events[0]['elapsed_s']);epochs.append(events[0]['time_resets'])
                row=[]
                for j,(e,d) in enumerate(zip(lanes,events)):
                    f=e.filter;max_norm_error[j]=max(max_norm_error[j],abs(float(np.linalg.norm(f.q))-1))
                    if len(times)%250==0:min_eigen[j]=min(min_eigen[j],float(np.linalg.eigvalsh(f.P).min()))
                    row.extend([*d['rpy_deg'],f.predicted_yaw,f.corrected_yaw,f.gravity_twist,f.gravity_bias,
                                *np.degrees(f.bias),*gravity_body(f.q),float(f.acc_used)])
                rows.append(row)
    a=np.asarray(rows);t=np.asarray(times);epochs=np.asarray(epochs)
    if not len(a):raise RuntimeError('No initialized samples to compare')
    delta=np.diff(np.array(stamps,dtype=np.int64))&0xffffffff
    values,counts=np.unique(delta,return_counts=True)
    selections=[(f'epoch_{epoch}',epochs==epoch) for epoch in np.unique(epochs)]
    selections += [(name,(t>=lo)&(t<hi)) for name,lo,hi in windows]
    periods={}
    for label,mask in selections:
        if mask.sum()<2:continue
        tt=t[mask];subset=a[mask];metrics={}
        for j,name in enumerate(('before','after')):
            d=subset[:,j*14:(j+1)*14];yaw=np.degrees(np.unwrap(np.radians(d[:,2])))
            metrics[name]=dict(samples=len(tt),start_s=float(tt[0]),end_s=float(tt[-1]),
                               yaw_change_deg=float(yaw[-1]-yaw[0]),
                               yaw_slope_deg_min=float(np.polyfit(tt-tt[0],yaw,1)[0]*60),
                               propagation_yaw_change_deg=float(np.degrees(d[:,3].sum())),
                               gravity_update_euler_yaw_change_deg=float(np.degrees(d[:,4].sum())),
                               gravity_update_twist_sum_deg=float(np.degrees(d[:,5].sum())),
                               gravity_update_twist_abs_sum_deg=float(np.degrees(np.abs(d[:,5]).sum())),
                               max_gravity_update_twist_rad=float(np.abs(d[:,5]).max()),
                               max_gravity_bias_increment_rad_s=float(np.abs(d[:,6]).max()),
                               roll_pitch_mean_deg=d[:,:2].mean(0).tolist(),roll_pitch_std_deg=d[:,:2].std(0).tolist(),
                               gyro_bias_final_deg_s=d[-1,7:10].tolist(),gravity_accept_fraction=float(d[:,13].mean()))
        tilt=np.degrees(np.arccos(np.clip(np.sum(subset[:,10:13]*subset[:,24:27],axis=1),-1,1)))
        periods[label]=dict(metrics=metrics,tilt_difference_old_new_rms_deg=float(np.sqrt(np.mean(tilt**2))),
                           tilt_difference_old_new_max_deg=float(tilt.max()))
    result=dict(recording=str(recording.resolve()),reference_sha256=hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),
                fixed_sha256=hashlib.sha256(Path(eskf.__file__).read_bytes()).hexdigest(),revision=eskf.ESKF_REVISION,
                raw_sha256=digest.hexdigest(),raw_stats=parser.stats,
                intervals_ms={str(v):int(c) for v,c in zip(values,counts)},
                time_discontinuities=int(((delta>100)|(delta==0)).sum()),
                common_initial_quaternion_l2_error=max_init_q_difference,common_initial_bias_error=max_init_bias_difference,
                min_covariance_eigenvalue_sampled=min_eigen,max_quaternion_norm_error=max_norm_error,
                external_heading_truth=False,periods=periods)
    (output/'comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    np.savez_compressed(output/'trace_50hz.npz',t=t[::10],states=a[::10],epoch=epochs[::10])
    plot(output,t[::10],a[::10],epochs[::10])
    return result


def plot(output,t,a,epochs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for j,(label,color) in enumerate((('ESKF before','#d68500'),('ESKF fixed','#087fbc'))):
        # Keep yaw discontinuities between initialization epochs explicit.
        for epoch in np.unique(epochs):
            take=epochs==epoch;d=a[take,j*14:(j+1)*14]
            axs[0].plot(t[take],np.degrees(np.unwrap(np.radians(d[:,2]))),color=color,label=label if epoch==epochs[0] else None)
        axs[1].plot(t,a[:,j*14],label=label+' roll',color=color)
        axs[2].plot(t,a[:,j*14+1],label=label+' pitch',color=color)
    for ax in axs:ax.grid(alpha=.2);ax.legend(fontsize=9);ax.set_ylabel('deg')
    axs[0].set_title('Relative yaw (Euler ZXY) | same raw inputs | no external heading truth')
    axs[1].set_title('Roll / about Y');axs[2].set_title('Pitch / about X')
    axs[-1].set_xlabel('Integrated sensor time (s)')
    fig.suptitle('Gravity-update yaw repair: frozen v1.1 vs constrained-gain v1.2',y=.985)
    fig.subplots_adjust(left=.09,right=.98,bottom=.07,top=.92,hspace=.32)
    fig.savefig(output/'before_after.png',dpi=150);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('recording');p.add_argument('--output',required=True)
    p.add_argument('--window',action='append',default=[]);args=p.parse_args();windows=[]
    for item in args.window:
        label,lo,hi=item.split(':');windows.append((label,float(lo),float(hi)))
    r=verify(args.recording,args.output,windows)
    print(json.dumps(dict(recording=r['recording'],raw_stats=r['raw_stats'],periods=r['periods']),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
