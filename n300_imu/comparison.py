"""Common-input EKF comparison, without using the sensor's attitude solution.

AHRS: unmodified upstream EKF, pinned under _vendor; fixed startup gyro bias.
Suh: Python adaptation of liviobisogni/quaternion-kalman-filter's 9-state
indirect filter and Suh adaptive external-acceleration covariance. Full-angle
errors replace half-angle errors; exponential propagation, dimensionally
consistent process noise and covariance reset are deliberate adaptations.
See README and _vendor/THIRD_PARTY.json for provenance and limitations.
"""

from collections import deque
import time
import numpy as np

from ._vendor.ahrs.filters.ekf import EKF
from .eskf import multiply, exp_quat, rotation, right_jacobian, rpy_degrees, skew
from .protocol import GRAVITY

NAMES = ("eskf", "ahrs", "suh")
LABELS = ("ESKF v1.2", "AHRS EKF", "Suh-IKF")


class AhrsEKF:
    def __init__(self, baseline):
        self.q = baseline.q.copy()
        self.bias = baseline.bias.copy()  # Upstream has no gyro-bias state.
        G = .5*np.vstack((-self.q[1:], self.q[0]*np.eye(3)+skew(self.q[1:])))
        P = G@baseline.P[:3, :3]@G.T + 1e-12*np.outer(self.q, self.q)
        self.impl = EKF(frequency=500., frame="NED", magnetic_ref=[1., 0., 0.],
                        P=P, var_acc=baseline.acc_direction_noise**2)
        # Explicit specific-force reference in OUR local Z-up frame. The
        # upstream NED preset happens to have this sign; no NED axis conversion.
        self.impl.a_ref = np.array([0., 0., 1.])
        self.gyro_noise = baseline.gyro_noise
        self.acc_used = False

    @property
    def P(self):
        return self.impl.P

    def update(self, gyro, acc, dt):
        # Upstream Q uses dt^2 times gyro sample variance. Convert the common
        # continuous noise density so all three use equal integrated Q.
        self.impl.g_noise = self.gyro_noise**2/dt
        self.q = self.impl.update(self.q, gyr=gyro-self.bias, acc=acc, dt=dt)
        self.acc_used = bool(np.linalg.norm(acc)>0)


class SuhCovariance:
    """Suh eq. 30--35 as in the pinned MATLAB implementation (M1=3, M2=2).

    The previous three residuals are used, preserving the upstream one-sample
    delay. gamma has units (m/s²)^2. No claim of separating sustained specific
    force from gravity using IMU alone.
    """
    def __init__(self, m1=3, m2=2, gamma=.1):
        self.residuals = deque((np.zeros(3) for _ in range(m1)), maxlen=m1)
        self.excess = deque((np.zeros(3) for _ in range(m2+1)), maxlen=m2+1)
        self.gamma = gamma
        self.active = False

    def estimate(self, predicted_covariance):
        residuals = np.array(self.residuals)
        U = residuals.T@residuals/len(residuals)
        values, vectors = np.linalg.eigh(U)
        mu = np.diag(vectors.T@predicted_covariance@vectors)
        excess = values-mu
        self.excess.append(excess)
        self.active = max(float(np.max(e)) for e in self.excess) >= self.gamma
        return (vectors*np.maximum(excess, 0))@vectors.T if self.active else np.zeros((3, 3))


class SuhIKF:
    def __init__(self, baseline):
        self.q, self.bias = baseline.q.copy(), baseline.bias.copy()
        self.acc_bias = np.zeros(3)
        self.P = np.zeros((9, 9))
        self.P[:6, :6] = baseline.P
        self.P[6:, 6:] = np.eye(3)*.03**2
        self.gyro_noise, self.bias_walk = baseline.gyro_noise, baseline.bias_walk
        self.acc_bias_walk = .0001
        self.R = np.eye(3)*(baseline.acc_direction_noise*GRAVITY)**2
        self.adaptation = SuhCovariance()
        self.Qa = np.zeros((3, 3))
        self.acc_used = False
        self.last_nis = None

    def update(self, gyro, acc, dt):
        if not 0 < dt <= .1:
            raise ValueError("Invalid integration interval")
        v = (np.asarray(gyro)-self.bias)*dt
        self.q = multiply(self.q, exp_quat(v))
        self.q /= np.linalg.norm(self.q)
        F = np.eye(9)
        F[:3, :3] = rotation(exp_quat(-v))
        F[:3, 3:6] = -right_jacobian(v)*dt
        Q = np.zeros((9, 9))
        qb = self.bias_walk**2
        Q[:3, :3] = np.eye(3)*(self.gyro_noise**2*dt+qb*dt**3/3)
        Q[:3, 3:6] = Q[3:6, :3] = -np.eye(3)*qb*dt**2/2
        Q[3:6, 3:6] = np.eye(3)*qb*dt
        Q[6:, 6:] = np.eye(3)*self.acc_bias_walk**2*dt
        self.P = F@self.P@F.T+Q
        self.acc_used, self.last_nis = False, None
        if np.linalg.norm(acc)<1e-6:
            return
        h = rotation(self.q).T@np.array([0., 0., GRAVITY])
        H = np.zeros((3, 9)); H[:, :3] = skew(h); H[:, 6:] = np.eye(3)
        self.Qa = self.adaptation.estimate(H@self.P@H.T+self.R)
        residual = np.asarray(acc)-h-self.acc_bias
        self.adaptation.residuals.append(residual.copy())
        R = self.R+self.Qa
        S = H@self.P@H.T+R
        K = np.linalg.solve(S, H@self.P).T
        self.last_nis = float(residual@np.linalg.solve(S, residual))
        delta = K@residual
        self.q = multiply(self.q, exp_quat(delta[:3]))
        self.q /= np.linalg.norm(self.q)
        self.bias += delta[3:6]
        self.acc_bias += delta[6:]
        A = np.eye(9)-K@H
        self.P = A@self.P@A.T+K@R@K.T
        reset = np.eye(9); reset[:3, :3] = right_jacobian(delta[:3])
        self.P = reset@self.P@reset.T
        self.P = (self.P+self.P.T)*.5
        self.acc_used = True


def snapshot(f):
    return dict(quat_wxyz=f.q.tolist(), rpy_deg=rpy_degrees(f.q),
                bias_rad_s=f.bias.tolist(), covariance_diag=np.diag(f.P).tolist(),
                acc_update=f.acc_used, acc_nis=getattr(f, "last_nis", None),
                acc_bias_m_s2=getattr(f, "acc_bias", np.zeros(3)).tolist(),
                external_acceleration=bool(getattr(getattr(f, "adaptation", None), "active", False)))


class Comparison:
    """Initialize once from the same stationary window, reset with the baseline."""
    def __init__(self):
        self.filters = None
        self.count = 0
        self.total_us = 0.
        self.max_us = 0.
        self.faults = {}

    def update(self, event, baseline):
        if not event["ready"]:
            self.filters = None
            event["algorithms"] = {}
            return
        start = time.perf_counter_ns()
        if self.filters is None:
            self.filters = dict(ahrs=AhrsEKF(baseline), suh=SuhIKF(baseline))
            self.faults = {}
        else:
            gyro, acc = np.array(event["gyro_rad_s"]), np.array(event["acc_m_s2"])
            for name, f in self.filters.items():
                if name in self.faults:
                    continue
                try:
                    f.update(gyro, acc, event["dt_s"])
                    if not np.isfinite(f.q).all() or not np.isfinite(f.P).all():
                        raise ValueError("nonfinite filter state")
                except (ValueError, np.linalg.LinAlgError, FloatingPointError) as exc:
                    # A comparison failure must not interrupt raw acquisition.
                    self.faults[name] = str(exc)
        results = {"eskf": {key: event[key] for key in
                            ("quat_wxyz", "rpy_deg", "bias_rad_s", "covariance_diag", "acc_update", "acc_nis")}}
        for name, f in self.filters.items():
            results[name] = {"error": self.faults[name]} if name in self.faults else snapshot(f)
        event["algorithms"] = results
        elapsed = (time.perf_counter_ns()-start)/1000
        self.count += 1; self.total_us += elapsed; self.max_us = max(self.max_us, elapsed)
        event["comparison_us"] = elapsed
