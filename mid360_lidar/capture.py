"""Capture live MID-360 over SSH, retaining exact UDP packets and a health report."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time

from .protocol import parse_data
from .transport import Transport, DEFAULT_HOST, DEFAULT_USER
from .wire import DATA


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--user", default=DEFAULT_USER)
    p.add_argument("--lidar-ip", default="192.168.1.132")
    p.add_argument("--host-ip", default="192.168.1.50")
    p.add_argument("--duration", type=float, default=30.)
    p.add_argument("--allow-zero-point-crc", action="store_true")
    p.add_argument("--output", type=Path)
    p.add_argument("--record", action="store_true", help="Save the full binary stream (.m360)")
    args = p.parse_args()
    output = args.output or Path("diagnostics/mid360")/datetime.now().strftime("capture_%Y%m%d_%H%M%S")
    output.mkdir(parents=True, exist_ok=True)
    t = Transport(args.lidar_ip, args.host_ip, host=args.host, user=args.user,
                  duration=args.duration, allow_zero_point_crc=args.allow_zero_point_crc)
    counts = {"point": 0, "imu": 0}
    first, last, stamps = {}, {}, {}
    max_gaps = {"point": 0, "imu": 0}
    statuses = []
    start = time.monotonic()
    complete = False
    try:
        if args.record:
            t.record_file = (output/"raw.m360").open("wb")
        t.connect()
        while not t.eof:
            if time.monotonic()-start > args.duration+25:
                raise TimeoutError("Capture exceeded deadline")
            for kind, raw, wall, mono in t.poll():
                if kind == DATA:
                    packet = parse_data(raw, wall, mono, allow_zero_point_crc=args.allow_zero_point_crc)
                    name = "imu" if packet.data_type == 0 else "point"
                    counts[name] += packet.count
                    first.setdefault(name, packet.timestamp_ns)
                    if name in last:
                        max_gaps[name] = max(max_gaps[name], packet.timestamp_ns-last[name])
                    last[name] = packet.timestamp_ns
                    if name not in stamps:
                        stamps[name] = raw.hex()
                else:
                    status = json.loads(raw)
                    statuses.append(status)
                    if status["type"] == "error":
                        raise RuntimeError(status["message"])
                    if status["type"] == "summary":
                        complete = True
        result = dict(complete=complete, counts=counts, duration_s=time.monotonic()-start,
                      sensor_span_s={k: (last[k]-v)/1e9 for k, v in first.items()},
                      max_packet_gap_ms={k: v/1e6 for k, v in max_gaps.items()},
                      bytes=t.byte_count, statuses=statuses, stderr=t.stderr.decode(errors="replace"))
        (output/"result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2))
        (output/"first_packets.json").write_text(json.dumps(stamps, indent=2))
        print(json.dumps({k: v for k, v in result.items() if k != "statuses"}, ensure_ascii=False, indent=2))
        return 0 if complete and counts["point"] and counts["imu"] else 2
    finally:
        t.close()
        if t.record_file:
            t.record_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
