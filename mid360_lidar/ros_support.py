"""ROS message construction, sensor clock mapping, and timed cloud assembly."""
import numpy as np
from .points import decode_points, ROS_POINT_DTYPE


class ClockMapper:
    """Use one sensor-to-host offset for points AND IMU.

    host_aligned anchors the first device timestamp to S600 wall-clock receipt.
    It preserves device dt; it is NOT hardware synchronization or measured delay.
    sensor mode requires time_type=1/2 and an epoch plausible relative to host.
    """
    def __init__(self, mode="host_aligned"):
        if mode not in ("host_aligned", "sensor"):
            raise ValueError("timestamp_mode must be host_aligned or sensor")
        self.mode = mode
        self.offset = None
        self.time_type = None
        self.last = {}
        self.generation = 0

    def map(self, packet):
        stream = "imu" if packet.data_type == 0 else "point"
        previous = self.last.get(stream)
        reset = (self.time_type is not None and self.time_type != packet.time_type)
        if previous is not None and packet.timestamp_ns < previous:
            # Small backward timestamps represent reordering: never republish them.
            if previous-packet.timestamp_ns < 1_000_000_000 and not reset:
                return None
            reset = True
        if reset:
            self.offset = None
            self.last.clear()
            self.generation += 1
        self.time_type = packet.time_type
        self.last[stream] = packet.timestamp_ns
        if self.mode == "sensor":
            if packet.time_type not in (1, 2) or abs(packet.receive_time_ns-packet.timestamp_ns) > 60_000_000_000:
                raise ValueError("sensor 时间模式需要与 S600 同一 UTC 时基的 PTP/GPS 时间戳")
            return packet.timestamp_ns
        if self.offset is None:
            self.offset = packet.receive_time_ns-packet.timestamp_ns
        return packet.timestamp_ns+self.offset


def stamp(message, ns, frame):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(int(ns), 1_000_000_000)
    message.header.frame_id = frame


def cloud_message(packets, first_stamp, frame, drop_zero=True):
    from sensor_msgs.msg import PointCloud2, PointField
    arrays = []
    base = packets[0].timestamp_ns
    for packet in packets:
        xyz, intensity, tag, offset = decode_points(packet)
        values = np.zeros(packet.count, dtype=ROS_POINT_DTYPE)
        for i, axis in enumerate(("x", "y", "z")):
            values[axis] = xyz[:, i]
        values["intensity"], values["tag"] = intensity, tag
        relative = offset+np.uint64(packet.timestamp_ns-base)
        if len(relative) and int(relative[-1]) > 0xFFFFFFFF:
            raise ValueError("Cloud duration exceeds uint32 offset_time")
        values["offset_time"] = relative
        values["time"] = relative.astype(np.float64)*1e-9
        values["timestamp"] = packet.timestamp_ns*1e-9+offset.astype(np.float64)*1e-9
        if drop_zero:
            values = values[np.any(xyz != 0, axis=1)]
        arrays.append(values)
    # Some NumPy versions repack structured dtypes in concatenate (40 -> 33
    # bytes here). Allocate the declared PointCloud2 layout explicitly.
    points = np.zeros(sum(len(a) for a in arrays), dtype=ROS_POINT_DTYPE)
    offset = 0
    for values in arrays:
        points[offset:offset+len(values)] = values
        offset += len(values)
    message = PointCloud2()
    stamp(message, first_stamp, frame)
    message.height, message.width = 1, len(points)
    types = {"x": PointField.FLOAT32, "y": PointField.FLOAT32, "z": PointField.FLOAT32,
             "intensity": PointField.FLOAT32, "tag": PointField.UINT8,
             "offset_time": PointField.UINT32, "time": PointField.FLOAT32, "timestamp": PointField.FLOAT64}
    message.fields = [PointField(name=name, offset=ROS_POINT_DTYPE.fields[name][1], datatype=types[name], count=1)
                      for name in ROS_POINT_DTYPE.names]
    message.is_bigendian = False
    message.point_step = ROS_POINT_DTYPE.itemsize
    message.row_step = message.point_step*message.width
    message.is_dense = True
    message.data = points.tobytes()
    return message


def imu_messages(packet, time_ns, frame):
    from sensor_msgs.msg import Imu
    for i, (gyro, accel) in enumerate(packet.imu()):
        msg = Imu()
        stamp(msg, time_ns+i*packet.interval_ns//max(1, packet.count-1), frame)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        msg.orientation_covariance[0] = -1.  # No attitude estimate, per sensor_msgs/Imu.
        # All-zero accel/gyro covariance = unknown, not measured zero uncertainty.
        yield msg
