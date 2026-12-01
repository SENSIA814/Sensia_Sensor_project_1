"""HI91 decoder, based on the supplied HI13 protocol manual §3.1–3.3.1.

No vendor runtime is used. Acceleration is factory-calibrated specific force,
including gravity at rest; it is not uncalibrated ADC data or free acceleration.
"""

import binascii
from dataclasses import dataclass
import math
import struct

GRAVITY = 9.80665
SYNC = b"\x5a\xa5"
ITEM_SIZES = {0x91: 76, 0x92: 48, 0x81: 104}


@dataclass(frozen=True)
class Sample:
    device_time_ms: int
    pps_sync_stamp: int
    temperature_c: int
    pressure_pa: float
    acc_g: tuple
    gyro_deg_s: tuple
    mag_ut: tuple
    device_rpy_deg: tuple
    device_quat_wxyz: tuple
    frame_hex: str

    def as_dict(self):
        # Frozen scalars/tuples need no recursive deepcopy at 500 Hz.
        data = self.__dict__.copy()
        data["acc_m_s2"] = [x * GRAVITY for x in self.acc_g]
        data["gyro_rad_s"] = [math.radians(x) for x in self.gyro_deg_s]
        return data


class Parser:
    """Incremental, bounded parser. CRC/length errors resynchronize bytewise.

    Every output owns its values (no reused mutable vendor frame object).
    Recognized non-HI91 items are skipped by their specified size; unknown
    items terminate payload decoding instead of searching inside float bytes.
    """

    def __init__(self):
        self.buffer = bytearray()
        self.stats = dict(bytes=0, frames=0, samples=0, crc_errors=0,
                          length_errors=0, discarded_bytes=0,
                          unsupported_items=0, invalid_values=0)

    def feed(self, data):
        self.stats["bytes"] += len(data)
        self.buffer.extend(data)
        out = []
        while len(self.buffer) >= 6:
            start = self.buffer.find(SYNC)
            if start != 0:
                count = start if start > 0 else len(self.buffer) - int(self.buffer[-1] == 0x5A)
                del self.buffer[:count]
                self.stats["discarded_bytes"] += count
                if len(self.buffer) < 6:
                    break
            size = struct.unpack_from("<H", self.buffer, 2)[0]
            if not 1 <= size <= 512:
                self.stats["length_errors"] += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < size + 6:
                break
            frame = bytes(self.buffer[:size + 6])
            expected = struct.unpack_from("<H", frame, 4)[0]
            if binascii.crc_hqx(frame[:4] + frame[6:], 0) != expected:
                self.stats["crc_errors"] += 1
                del self.buffer[0]
                continue
            del self.buffer[:size + 6]
            self.stats["frames"] += 1
            offset = 6
            while offset < len(frame):
                tag = frame[offset]
                item_size = ITEM_SIZES.get(tag)
                if item_size is None:
                    self.stats["unsupported_items"] += 1
                    break
                if offset + item_size > len(frame):
                    self.stats["length_errors"] += 1
                    break
                if tag == 0x91:
                    pps, temp, pressure, stamp = struct.unpack_from("<HbfI", frame, offset + 1)
                    floats = struct.unpack_from("<16f", frame, offset + 12)
                    if not all(math.isfinite(x) for x in (pressure, *floats)):
                        self.stats["invalid_values"] += 1
                    else:
                        out.append(Sample(stamp, pps, temp, pressure, floats[:3],
                                          floats[3:6], floats[6:9], floats[9:12],
                                          floats[12:16], frame.hex()))
                        self.stats["samples"] += 1
                else:
                    self.stats["unsupported_items"] += 1
                offset += item_size
        return out
