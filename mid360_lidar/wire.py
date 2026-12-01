"""Versioned, bounded binary SSH/recording framing; never pickle."""
import json
import struct

HEADER = struct.Struct("<4sBIQQ")
MAGIC = b"M36\x01"
DATA, STATUS = 1, 2
MAX_PAYLOAD = 1_000_000


def encode(kind, data, wall_ns=0, mono_ns=0):
    if kind not in (DATA, STATUS) or len(data) > MAX_PAYLOAD:
        raise ValueError("Invalid stream record")
    return HEADER.pack(MAGIC, kind, len(data), wall_ns, mono_ns)+data


def status_record(status):
    return encode(STATUS, json.dumps(status, ensure_ascii=False, allow_nan=False).encode())


class Decoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        records, offset = [], 0
        while len(self.buffer)-offset >= HEADER.size:
            magic, kind, length, wall, mono = HEADER.unpack_from(self.buffer, offset)
            if magic != MAGIC or kind not in (DATA, STATUS) or length > MAX_PAYLOAD:
                raise ValueError("Invalid MID360 stream framing")
            end = offset+HEADER.size+length
            if len(self.buffer) < end:
                break
            records.append((kind, bytes(self.buffer[offset+HEADER.size:end]), wall, mono))
            offset = end
        del self.buffer[:offset]
        if len(self.buffer) > MAX_PAYLOAD+HEADER.size:
            raise ValueError("MID360 stream buffer overflow")
        return records

    def finish(self):
        if self.buffer:
            raise ValueError("Truncated MID360 stream")
