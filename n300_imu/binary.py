"""Versioned lossless internal transport; public JSON remains available.

Integers, especially nanosecond timestamps, never pass through float64.
All 17 sensor floats use float64 to preserve the existing Python values exactly.
"""
import math
import struct
from .protocol import Sample

HEADER = struct.Struct('<4sQQIHb17dHH')
MAX_FRAME = 518
MAX_FRAME_ID = 1024


def encode(sample, stamp_ns, receive_time_ns, frame_id):
    frame = frame_id.encode('utf-8')
    source = bytes.fromhex(sample.frame_hex)
    if len(frame)>MAX_FRAME_ID or len(source)>MAX_FRAME: raise ValueError('N300 binary field too long')
    floats = (sample.pressure_pa, *sample.acc_g, *sample.gyro_deg_s, *sample.mag_ut,
              *sample.device_rpy_deg, *sample.device_quat_wxyz)
    if not all(math.isfinite(x) for x in floats): raise ValueError('Nonfinite N300 value')
    return HEADER.pack(b'N3B1', stamp_ns, receive_time_ns, sample.device_time_ms,
        sample.pps_sync_stamp, sample.temperature_c, *floats, len(frame), len(source))+frame+source


def decode(data):
    if len(data)<HEADER.size: raise ValueError('Truncated N300 binary header')
    values = HEADER.unpack_from(data)
    magic, ns, received, device, pps, temp = values[:6]
    f = values[6:23]
    nf, nr = values[23:]
    if magic!=b'N3B1' or nf>MAX_FRAME_ID or nr>MAX_FRAME or len(data)!=HEADER.size+nf+nr:
        raise ValueError('Invalid N300 binary layout/version')
    if not all(math.isfinite(x) for x in f): raise ValueError('Nonfinite N300 value')
    frame = bytes(data[HEADER.size:HEADER.size+nf]).decode('utf-8')
    raw = bytes(data[HEADER.size+nf:]).hex()
    sample = Sample(device, pps, temp, f[0], f[1:4], f[4:7], f[7:10], f[10:13], f[13:17], raw)
    return sample, ns, received, frame
