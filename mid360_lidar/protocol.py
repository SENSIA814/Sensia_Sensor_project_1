"""Livox MID-360 protocol, little endian, independent of ROS and vendor SDK.

Reference: Livox-SDK/livox_wiki_en, livox_eth_protocol_mid360.md.
Command CRC16: CCITT-FALSE; command CRC32: payload only; data CRC32:
timestamp plus payload. Unknown versions/formats and malformed frames fail closed.
"""

from dataclasses import dataclass
import binascii
import math
import socket
import struct
import zlib


class ProtocolError(ValueError):
    pass


@dataclass(frozen=True)
class Command:
    sequence: int
    command: int
    kind: int
    sender: int
    payload: bytes


def pack_command(command, sequence, payload=b"", *, kind=0, sender=0):
    if len(payload) > 1376:
        raise ProtocolError("Command exceeds 1400 bytes")
    header = struct.pack("<BBHIHBB6x", 0xAA, 0, len(payload)+24,
                         sequence, command, kind, sender)
    return header + struct.pack("<HI", binascii.crc_hqx(header, 0xFFFF),
                                zlib.crc32(payload)) + payload


def parse_command(raw):
    if len(raw) < 24 or len(raw) > 1400:
        raise ProtocolError("Invalid command size")
    sof, version, size, seq, cmd, kind, sender = struct.unpack_from("<BBHIHBB", raw)
    if sof != 0xAA or version != 0 or size != len(raw):
        raise ProtocolError("Invalid command header")
    crc16, crc32 = struct.unpack_from("<HI", raw, 18)
    if crc16 != binascii.crc_hqx(raw[:18], 0xFFFF) or crc32 != zlib.crc32(raw[24:]):
        raise ProtocolError("Command CRC mismatch")
    if kind not in (0, 1) or sender not in (0, 1):
        raise ProtocolError("Unknown command type/sender")
    return Command(seq, cmd, kind, sender, raw[24:])


def pack_parameters(values):
    return struct.pack("<HH", len(values), 0) + b"".join(
        struct.pack("<HH", key, len(value))+value for key, value in values.items())


def parse_parameters(payload, *, response=False):
    if response:
        if len(payload) < 3 or payload[0] != 0:
            raise ProtocolError("Parameter query failed: " + payload.hex())
        count, = struct.unpack_from("<H", payload, 1)
        offset = 3
    else:
        if len(payload) < 4:
            raise ProtocolError("Truncated parameters")
        count, = struct.unpack_from("<H", payload)
        offset = 4
    values = {}
    for _ in range(count):
        if offset+4 > len(payload):
            raise ProtocolError("Truncated key/value header")
        key, length = struct.unpack_from("<HH", payload, offset)
        offset += 4
        if offset+length > len(payload) or key in values:
            raise ProtocolError("Truncated/duplicate key/value")
        values[key] = payload[offset:offset+length]
        offset += length
    if offset != len(payload):
        raise ProtocolError("Trailing parameter bytes")
    return values


def host_endpoint(ip, destination, source):
    return socket.inet_aton(ip) + struct.pack("<HH", destination, source)


def discovery_info(command):
    p = command.payload
    if (command.command != 0 or command.kind != 1 or command.sender != 1
            or len(p) != 24 or p[0] != 0):
        raise ProtocolError("Invalid discovery acknowledgement")
    return dict(device_type=p[1], serial=p[2:18].split(b"\0", 1)[0].decode("ascii", "replace"),
                lidar_ip=socket.inet_ntoa(p[18:22]), command_port=struct.unpack_from("<H", p, 22)[0])


@dataclass(frozen=True)
class DataPacket:
    raw: bytes
    interval_ns: int
    count: int
    udp_counter: int
    frame_counter: int
    data_type: int
    time_type: int
    timestamp_ns: int
    receive_time_ns: int = 0
    receive_monotonic_ns: int = 0
    crc_verified: bool = True

    def points(self):
        """Yield x/y/z in metres, intensity, tag, sensor timestamp in ns."""
        formats = {1: ("<iiiBB", .001), 2: ("<hhhBB", .01), 3: ("<IHHBB", .001)}
        if self.data_type not in formats:
            raise ProtocolError("Not a point packet")
        fmt, scale = formats[self.data_type]
        for i, (a, b, c, intensity, tag) in enumerate(struct.iter_unpack(fmt, self.raw[36:])):
            if self.data_type == 3:
                theta, phi = math.radians(b*.01), math.radians(c*.01)
                radius = a*scale
                xyz = (radius*math.sin(theta)*math.cos(phi),
                       radius*math.sin(theta)*math.sin(phi), radius*math.cos(theta))
            else:
                xyz = (a*scale, b*scale, c*scale)
            offset = i*self.interval_ns//max(1, self.count-1)
            yield (*xyz, intensity, tag, self.timestamp_ns+offset)

    def imu(self):
        """Yield angular velocity (rad/s), specific force (m/s²); no attitude."""
        if self.data_type != 0:
            raise ProtocolError("Not an IMU packet")
        for values in struct.iter_unpack("<6f", self.raw[36:]):
            if not all(math.isfinite(x) for x in values):
                raise ProtocolError("Non-finite IMU sample")
            yield values[:3], tuple(v*9.80665 for v in values[3:])


def parse_data(raw, receive_time_ns=0, receive_monotonic_ns=0, *, allow_zero_point_crc=False):
    if len(raw) < 36:
        raise ProtocolError("Truncated data header")
    version, size, interval, count, udp, frame, kind, clock = struct.unpack_from("<BHHHHBBB", raw)
    if version != 0 or size != len(raw) or kind not in (0, 1, 2, 3) or clock not in (0, 1, 2):
        raise ProtocolError("Invalid data header/version/type")
    point_size = (24, 14, 8, 10)[kind]
    if count < 1 or len(raw) != 36+count*point_size:
        raise ProtocolError("Data count/length mismatch")
    expected_crc = struct.unpack_from("<I", raw, 24)[0]
    crc_verified = expected_crc == zlib.crc32(raw[28:])
    # Observed on MID-360 firmware 13.18.2.40.
    # Explicit compatibility only: IMU and nonzero mismatches remain strict.
    if not crc_verified and not (allow_zero_point_crc and kind != 0 and expected_crc == 0):
        raise ProtocolError("Data CRC mismatch")
    timestamp, = struct.unpack_from("<Q", raw, 28)
    return DataPacket(raw, interval*100, count, udp, frame, kind, clock,
                      timestamp, receive_time_ns, receive_monotonic_ns, crc_verified)
