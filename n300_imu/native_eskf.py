"""Optional fixed-size Eigen kernel; same Python state/API and NumPy fallback."""
import ctypes
import os
from pathlib import Path
import numpy as np
from .eskf import AttitudeESKF
from .protocol import GRAVITY


class NativeAttitudeESKF(AttitudeESKF):
    def __init__(self, *args, **kwargs):
        super().__init__(*args,**kwargs)
        root=Path(__file__).parent
        source_build=root/'native/build/libn300_eskf.so'
        library=source_build if source_build.exists() else next(root.glob('_eskf_kernel*.so'),source_build)
        self.lib=ctypes.CDLL(str(library))
        if self.lib.n300_eskf_abi()!=1:raise RuntimeError('N300 native ESKF ABI mismatch')
        ptr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        self.lib.n300_predict.argtypes=[ptr,ptr,ptr,ptr,ctypes.c_double,ctypes.c_double,ctypes.c_double]
        self.lib.n300_correct.argtypes=[ptr,ptr,ptr,ptr,ctypes.c_double,ctypes.c_double,ptr]
        self.result=np.empty(10,dtype=np.float64)
        self.backend='eigen-fp64';self.backend_error=''

    def predict(self, gyro, dt):
        if not 0<dt<=.1:raise ValueError('Integration step must be in (0, 0.1] seconds')
        if self.backend=='numpy-fallback':return super().predict(gyro,dt)
        gyro=np.ascontiguousarray(gyro,dtype=np.float64)
        if gyro.shape!=(3,):raise ValueError('gyro must have three components')
        code=self.lib.n300_predict(self.q,self.bias,self.P,gyro,dt,self.gyro_noise,self.bias_walk)
        if code:
            self.backend='numpy-fallback';self.backend_error='Native predict rejected state: '+str(code)
            super().predict(gyro,dt)

    def correct_acc(self, acc):
        if self.backend=='numpy-fallback':return super().correct_acc(acc)
        acc=np.ascontiguousarray(acc,dtype=np.float64)
        if acc.shape!=(3,):raise ValueError('acc must have three components')
        code=self.lib.n300_correct(self.q,self.bias,self.P,acc,GRAVITY,self.acc_direction_noise,self.result)
        if code:
            self.backend='numpy-fallback';self.backend_error='Native correction rejected state: '+str(code)
            return super().correct_acc(acc)
        self.last_nis=None if np.isnan(self.result[0]) else float(self.result[0])
        self.acc_used=bool(self.result[1]);self.last_acc_correction=self.result[2:8].copy()
        self.last_gravity_angle_component=float(self.result[8]);self.last_gravity_bias_component=float(self.result[9])


def make_filter():
    choice=os.environ.get('N300_ESKF_BACKEND','auto')
    if choice not in ('auto','numpy','native'):raise ValueError('Invalid N300_ESKF_BACKEND')
    error=''
    if choice!='numpy':
        try:return NativeAttitudeESKF()
        except (OSError,RuntimeError,AttributeError) as exc:
            if choice=='native':raise
            error=str(exc)
    result=AttitudeESKF();result.backend='numpy';result.backend_error=error
    return result
