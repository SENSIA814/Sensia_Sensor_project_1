"""Paired old/fixed ESKF on independent known-truth 500 Hz trajectories."""

import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from n300_imu import eskf
from n300_imu.benchmark import CASES, trajectory
from n300_imu.verify_yaw_fix import reference_module


def run():
    root=Path('diagnostics/n300_imu/yaw_fix/synthetic');root.mkdir(parents=True,exist_ok=True)
    old=reference_module();results=[]
    for case in CASES:
        for seed in (11,29,47):
            t,truth,acc,gyro,bias=trajectory(case,seed)
            filters=[old.AttitudeESKF(),eskf.AttitudeESKF()]
            for f in filters:
                f.initialize(acc[:1000].mean(0),gyro[:1000].mean(0),gyro[:1000].std(0)/np.sqrt(1000))
            q=np.zeros((len(t)-1000,2,4));bg=np.zeros((len(q),2,3))
            for k,i in enumerate(range(1000,len(t))):
                for j,f in enumerate(filters):
                    f.predict(gyro[i],.002);f.correct_acc(acc[i]);q[k,j]=f.q;bg[k,j]=f.bias
            actual_up=truth[1000:].inv().apply(np.tile([0,0,1.],(len(q),1)))
            true_yaw=truth[1000:].as_euler('ZXY')[:,0]
            selected=t[1000:]>=5;tail=t[1000:]>=t[-1]-5
            metrics={}
            for j,name in enumerate(('before','after')):
                estimated=Rotation.from_quat(q[:,j][:,[1,2,3,0]])
                up=estimated.inv().apply(np.tile([0,0,1.],(len(q),1)))
                tilt=np.degrees(np.arccos(np.clip(np.sum(up*actual_up,axis=1),-1,1)))
                yaw=(estimated.as_euler('ZXY')[:,0]-true_yaw+np.pi)%(2*np.pi)-np.pi
                full=np.degrees((truth[1000:].inv()*estimated).magnitude())
                metrics[name]=dict(tilt_rmse_deg=float(np.sqrt(np.mean(tilt[selected]**2))),
                                   tilt_max_deg=float(tilt[selected].max()),
                                   yaw_error_rmse_deg=float(np.degrees(np.sqrt(np.mean(yaw[selected]**2)))),
                                   yaw_error_final_deg=float(np.degrees(yaw[-1])),
                                   orientation_rmse_deg=float(np.sqrt(np.mean(full[selected]**2))),
                                   bias_final5s_error_deg_s=np.degrees((bg[tail,j]-bias[1000:][tail]).mean(0)).tolist())
            result=dict(case=case,seed=seed,rate_hz=500,metrics=metrics);results.append(result)
            (root/'results.json').write_text(json.dumps(results,indent=2))
            print(json.dumps(result),flush=True)
    return results


if __name__=='__main__':run()
