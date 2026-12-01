"""Explicit N300 RFU coordinates, SI units and host-anchored device time."""
from .protocol import GRAVITY
import math


class ClockMapper:
    def __init__(self):
        self.last_device = self.last_ns = None
        self.resets = self.duplicates = 0

    def map(self, stamp_ms, receive_ns):
        if self.last_device is None:
            result = receive_ns
        else:
            delta = (stamp_ms - self.last_device) & 0xffffffff
            if delta == 0:
                self.duplicates += 1
                return None
            if delta > 100:
                self.resets += 1
                result = max(receive_ns, self.last_ns + 1)
            else:
                result = self.last_ns + delta * 1_000_000
        self.last_device, self.last_ns = stamp_ms, result
        return result


def stamp(msg, ns, frame):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(ns), 1_000_000_000)
    msg.header.frame_id = frame
    return msg


def imu_message(sample, ns, frame, estimate=None):
    from sensor_msgs.msg import Imu
    msg = stamp(Imu(), ns, frame)
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (
        math.radians(x) for x in sample.gyro_deg_s)
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (
        x * GRAVITY for x in sample.acc_g)
    msg.orientation_covariance[0] = -1.
    if estimate and estimate["ready"]:
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = estimate["quat_wxyz"]
        # All zeros means unknown: the ESKF internal error state covariance is
        # not advertised as a calibrated absolute orientation uncertainty.
        msg.orientation_covariance[0] = 0.
    return msg
