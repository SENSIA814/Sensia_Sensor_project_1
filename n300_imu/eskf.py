"""Six-error-state multiplicative EKF (attitude + gyro bias).

Hamilton quaternion q=[w,x,y,z] rotates sensor RFU -> local world, Z up.
Right/local perturbation: q_true = q * Exp(delta_theta).
Reference: J. Solà, Quaternion kinematics for the error-state Kalman filter,
2017, https://arxiv.org/abs/1711.02508, local error and reset equations.
NumPy reference with an optional equivalent fixed-size Eigen kernel; no
AHRS/EKF package or device attitude is used.

Gravity-only updates use a constrained Kalman gain: angle and gyro-bias
increments have no component along predicted gravity. This conservatively
prevents covariance cross-coupling from treating gravity as a heading or
vertical gyro-bias observation. The same gain is used in the Joseph update;
quaternion integration and the existing local-error reset are retained.
"""

from collections import deque
import math
import numpy as np

from .protocol import GRAVITY

ESKF_REVISION = "1.2-gravity-constrained"


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw*bw-ax*bx-ay*by-az*bz,
                     aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw])


def exp_quat(v):
    v = np.asarray(v, dtype=float)
    angle = np.linalg.norm(v)
    # Equivalent to 0.5*sinc(angle/(2*pi)); avoid NumPy's general indexing
    # and sinc dispatch for a single scalar on the S600's 500 Hz hot path.
    scale = math.sin(angle/2)/angle if angle else .5
    return np.array([math.cos(angle/2), scale*v[0], scale*v[1], scale*v[2]])


def cross3(a, b):
    """Three-dimensional cross product without general N-D axis dispatch."""
    ax, ay, az = a
    bx, by, bz = b
    return np.array([ay*bz-az*by, az*bx-ax*bz, ax*by-ay*bx])


def rotation(q):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def from_rpy(roll, pitch, yaw):
    """Manufacturer convention: Rz(yaw) Rx(pitch) Ry(roll), radians."""
    return multiply(multiply(exp_quat([0, 0, yaw]), exp_quat([pitch, 0, 0])),
                    exp_quat([0, roll, 0]))


def rpy_degrees(q):
    r = rotation(q)
    pitch = math.asin(min(1., max(-1., float(r[2, 1]))))
    if abs(math.cos(pitch)) > 1e-7:
        roll, yaw = math.atan2(-r[2, 0], r[2, 2]), math.atan2(-r[0, 1], r[1, 1])
    else:
        # Euler angles are not unique at pitch +/-90; quaternion remains valid.
        roll, yaw = 0., math.atan2(r[1, 0], r[0, 0])
    return [math.degrees(x) for x in (roll, pitch, yaw)]


def right_jacobian(v):
    a = np.linalg.norm(v)
    k = skew(v)
    if a < 1e-5:
        return np.eye(3) - .5*k + k@k/6
    return np.eye(3) - (1-math.cos(a))/a**2*k + (a-math.sin(a))/a**3*(k@k)


class AttitudeESKF:
    def __init__(self, gyro_noise=.004, bias_walk=.00015, acc_direction_noise=.025):
        self.gyro_noise = gyro_noise       # rad/s/sqrt(Hz), tune with real logs
        self.bias_walk = bias_walk         # rad/s^2/sqrt(Hz)
        self.acc_direction_noise = acc_direction_noise
        self.q = np.array([1., 0., 0., 0.])
        self.bias = np.zeros(3)
        self.P = np.eye(6)
        self.last_nis = None
        self.acc_used = False
        self.last_acc_correction = np.zeros(6)
        self.last_gravity_angle_component = 0.
        self.last_gravity_bias_component = 0.

    def initialize(self, acc, gyro_bias, bias_std=None):
        a = np.array(acc, dtype=float, copy=True)
        a /= np.linalg.norm(a)
        pitch = math.asin(float(np.clip(a[1], -1, 1)))
        roll = math.atan2(-a[0], a[2])
        self.q = from_rpy(roll, pitch, 0.)
        self.bias = np.asarray(gyro_bias, dtype=float).copy()
        bs = np.full(3, np.deg2rad(.08)) if bias_std is None else np.maximum(bias_std, np.deg2rad(.03))
        # Uncertainty about local vertical is not observable from acceleration.
        g = rotation(self.q).T @ np.array([0., 0., 1.])
        self.P = np.zeros((6, 6))
        self.P[:3, :3] = np.eye(3)*np.deg2rad(3)**2 + np.outer(g,g)*np.deg2rad(30)**2
        self.P[3:, 3:] = np.diag(bs**2)
        self.acc_used, self.last_nis = False, None
        self.last_acc_correction.fill(0.)
        self.last_gravity_angle_component = self.last_gravity_bias_component = 0.

    def predict(self, gyro, dt):
        if not 0 < dt <= .1:
            raise ValueError("Integration step must be in (0, 0.1] seconds")
        omega_dt = (np.asarray(gyro)-self.bias)*dt
        self.q = multiply(self.q, exp_quat(omega_dt))
        self.q /= np.linalg.norm(self.q)
        f = np.eye(6)
        f[:3, :3] = rotation(exp_quat(-omega_dt))
        f[:3, 3:] = -right_jacobian(omega_dt)*dt
        # Continuous white gyro noise + bias random walk, including cross terms.
        qn = np.zeros((6, 6))
        qb = self.bias_walk**2
        qn[:3, :3] = np.eye(3)*(self.gyro_noise**2*dt + qb*dt**3/3)
        qn[:3, 3:] = qn[3:, :3] = -np.eye(3)*qb*dt**2/2
        qn[3:, 3:] = np.eye(3)*qb*dt
        self.P = f@self.P@f.T + qn
        self.P = (self.P+self.P.T)*.5

    def correct_acc(self, acc):
        a = np.asarray(acc, dtype=float)
        norm = np.linalg.norm(a)
        self.acc_used, self.last_nis = False, None
        self.last_acc_correction.fill(0.)
        self.last_gravity_angle_component = 0.
        self.last_gravity_bias_component = 0.
        deviation = abs(norm-GRAVITY)
        if norm < 1e-6 or deviation > .15*GRAVITY:
            return
        h = rotation(self.q).T @ np.array([0., 0., 1.])
        z = a/norm
        # A 2D tangent residual avoids treating the normalized vector's radial
        # component as a third independent gravity observation.
        axis = np.eye(3)[np.argmin(abs(h))]
        t1 = cross3(h, axis); t1 /= np.linalg.norm(t1)
        tangent = np.array([t1, cross3(h, t1)])
        H = np.zeros((2, 6)); H[:, :3] = tangent@skew(h)
        residual = tangent@(z-h)
        variance = self.acc_direction_noise**2 * (1+(deviation/(.035*GRAVITY))**2)
        R = np.eye(2)*variance
        S = H@self.P@H.T+R
        self.last_nis = float(residual @ np.linalg.solve(S, residual))
        if self.last_nis > 9.21034 or z@h < .5:
            return
        K = np.linalg.solve(S, H@self.P).T
        # Gravity measures tilt, not a rotation about itself. P's cross terms
        # can otherwise give K an unobservable component even though H@[h,0]
        # is zero. Constrain BOTH state increments, not the displayed Euler yaw.
        # This intentionally forgoes some cross-state bias information during
        # excitation in return for a conservative gravity-only observation.
        K[:3] -= np.outer(h, h@K[:3])
        K[3:] -= np.outer(h, h@K[3:])
        correction = K@residual
        self.last_acc_correction = correction.copy()
        self.last_gravity_angle_component = float(h@correction[:3])
        self.last_gravity_bias_component = float(h@correction[3:])
        self.q = multiply(self.q, exp_quat(correction[:3]))
        self.q /= np.linalg.norm(self.q)
        self.bias += correction[3:]
        A = np.eye(6)-K@H
        self.P = A@self.P@A.T + K@R@K.T  # Joseph with the actual constrained gain
        reset = np.eye(6)
        reset[:3, :3] = right_jacobian(correction[:3])
        self.P = reset@self.P@reset.T
        self.P = (self.P+self.P.T)*.5
        self.acc_used = True


class Estimator:
    """Sensor-clock handling and a two-second stationary startup window."""

    def __init__(self, calibration_seconds=2.0):
        from .native_eskf import make_filter
        self.filter = make_filter()
        self.calibration_seconds = calibration_seconds
        self.window = deque()
        self.ready = False
        self.last_stamp = None
        self.elapsed = 0.
        self.resets = 0
        self.duplicates = 0
        self.intervals = deque(maxlen=200)
        self.rate_hz = 0.
        self.rate_counter = 0
        self.note = "请静置 IMU，正在估计陀螺零偏"

    def update(self, sample, detailed=True):
        data = sample.as_dict()
        stamp = sample.device_time_ms
        dt = 0.
        if self.last_stamp is not None:
            delta = (stamp-self.last_stamp) & 0xFFFFFFFF
            if delta == 0:
                self.duplicates += 1
                return None
            dt = delta*.001
            if dt > .1:
                self.ready = False; self.window.clear(); self.intervals.clear()
                self.rate_hz = 0.
                self.resets += 1
                self.note = "设备时间跳变/采样中断，重新静置初始化"
                dt = 0.
            else:
                self.intervals.append(dt)
                self.rate_counter += 1
                if len(self.intervals)<5 or self.rate_counter % 50 == 0:
                    self.rate_hz = 1/float(np.median(self.intervals))
        self.last_stamp = stamp
        self.elapsed += dt
        acc = np.asarray(data["acc_m_s2"])
        gyro = np.asarray(data["gyro_rad_s"])
        if not self.ready:
            stationary = (abs(np.linalg.norm(acc)-GRAVITY) < .08*GRAVITY
                          and np.linalg.norm(gyro) < np.deg2rad(1.5))
            if not stationary:
                self.window.clear()
                self.note = "检测到运动，请静置至少 2 秒"
            else:
                self.window.append((self.elapsed, acc, gyro))
                while len(self.window)>1 and self.elapsed-self.window[0][0] > self.calibration_seconds+.05:
                    self.window.popleft()
                if self.elapsed-self.window[0][0] >= self.calibration_seconds and len(self.window)>=20:
                    aa = np.array([r[1] for r in self.window])
                    gg = np.array([r[2] for r in self.window])
                    # This unit has ~0.31 deg/s single-axis sample noise at rest.
                    # Gate the window mean separately so sustained slow rotation
                    # is not accepted merely by widening the sample-noise gate.
                    if (max(aa.std(axis=0)) < .12 and max(gg.std(axis=0)) < np.deg2rad(.6)
                            and np.linalg.norm(gg.mean(axis=0)) < np.deg2rad(.5)):
                        self.filter.initialize(aa.mean(axis=0), gg.mean(axis=0), gg.std(axis=0)/math.sqrt(len(gg)))
                        self.ready = True; self.window.clear()
                        self.note = "ESKF v1.2 已运行 · Yaw 为相对航向"
                    else:
                        self.note = "静置数据波动较大，继续等待"
        elif dt:
            self.filter.predict(gyro, dt)
            self.filter.correct_acc(acc)
        if not detailed:
            # ROS Imu needs only readiness and quaternion at 500 Hz. Expensive
            # Euler/linear-acceleration/debug formatting belongs to the 50 Hz
            # sample topic; the numerical integration above still runs always.
            return dict(ready=self.ready,quat_wxyz=self.filter.q.tolist() if self.ready else None)
        progress = min(1., (self.elapsed-self.window[0][0])/self.calibration_seconds) if self.window else float(self.ready)
        data.update(type="sample", elapsed_s=self.elapsed, dt_s=dt,
                    ready=self.ready, calibration_progress=progress, note=self.note,
                    rate_hz=self.rate_hz,
                    time_resets=self.resets, duplicates=self.duplicates,
                    quat_wxyz=None, rpy_deg=None, linear_acc_body_m_s2=None,
                    linear_acc_world_m_s2=None, bias_rad_s=None,
                    acc_update=False, acc_nis=None, covariance_diag=None)
        data.update(eskf_revision=ESKF_REVISION,acc_correction_rad=None,
                    acc_bias_correction_rad_s=None,acc_gravity_angle_component_rad=0.,
                    acc_gravity_bias_component_rad_s=0.)
        if self.ready:
            f = self.filter; r = rotation(f.q)
            data.update(quat_wxyz=f.q.tolist(), rpy_deg=rpy_degrees(f.q),
                        linear_acc_body_m_s2=(acc-r.T@np.array([0,0,GRAVITY])).tolist(),
                        linear_acc_world_m_s2=(r@acc-np.array([0,0,GRAVITY])).tolist(),
                        bias_rad_s=f.bias.tolist(), acc_update=f.acc_used,
                        acc_nis=f.last_nis, covariance_diag=np.diag(f.P).tolist(),
                        acc_correction_rad=f.last_acc_correction[:3].tolist(),
                        acc_bias_correction_rad_s=f.last_acc_correction[3:].tolist(),
                        acc_gravity_angle_component_rad=f.last_gravity_angle_component,
                        acc_gravity_bias_component_rad_s=f.last_gravity_bias_component)
        return data
