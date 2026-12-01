"""S600 stdlib acquisition agent; binary stdout; stdin EOF means disconnect."""
import argparse
import os
import queue
import signal
import sys
import threading
import time

from .driver import Config, Driver
from .wire import DATA, encode, status_record


def arguments(parser=None):
    p = parser or argparse.ArgumentParser(description=__doc__)
    p.add_argument("--lidar-ip", required=True)
    p.add_argument("--host-ip", required=True, help="S600 address on the lidar cable")
    p.add_argument("--duration", type=float, default=0.)
    p.add_argument("--passive", action="store_true", help="Receive only; do not send configuration")
    p.add_argument("--stdio-control", action="store_true")
    p.add_argument("--allow-zero-point-crc", action="store_true",
                   help="Explicit compatibility for firmware with zero point CRC; counted as unverified")
    return p


def main():
    args = arguments().parse_args()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    pending = queue.Queue(maxsize=8)
    transport_drops = 0
    driver = Driver(Config(args.lidar_ip, args.host_ip, allow_zero_point_crc=args.allow_zero_point_crc))
    error = None

    def write_output():
        try:
            while True:
                data = pending.get()
                if data is None:
                    return
                view = memoryview(data)
                while view:
                    count = os.write(sys.stdout.fileno(), view)
                    view = view[count:]
        except (BrokenPipeError, OSError):
            stop.set()

    def watch_stdin():
        # Only quit/EOF are supported: arbitrary text never executes a command.
        for line in sys.stdin:
            if line.strip() == "quit":
                break
        stop.set()

    def enqueue(data, packets=0):
        nonlocal transport_drops
        try:
            pending.put_nowait(data)
        except queue.Full:
            # No acquisition blocking behind a slow SSH client. Count affected packets.
            transport_drops += packets
            return False
        return True

    writer = threading.Thread(target=write_output, daemon=True)
    writer.start()
    if args.stdio_control:
        threading.Thread(target=watch_stdin, daemon=True).start()
    try:
        driver.open()
        if not args.passive:
            driver.configure()
        enqueue(status_record(dict(type="connected", **driver.status())))
        started = last_flush = last_status = time.monotonic()
        batch, packet_count = bytearray(), 0
        while not stop.is_set() and (args.duration <= 0 or time.monotonic()-started < args.duration):
            for kind, packet in driver.poll(.02):
                if kind in ("point", "imu"):
                    batch.extend(encode(DATA, packet.raw, packet.receive_time_ns, packet.receive_monotonic_ns))
                    packet_count += 1
            now = time.monotonic()
            if now-last_status >= 1.:
                batch.extend(status_record(dict(type="status", **driver.status(),
                                                transport_drops_packets=transport_drops)))
                last_status = now
            if batch and (now-last_flush >= .03 or len(batch) >= 128*1024):
                enqueue(bytes(batch), packet_count)
                batch.clear()
                packet_count = 0
                last_flush = now
        if batch:
            enqueue(bytes(batch), packet_count)
    except Exception as exc:
        error = str(exc)
        enqueue(status_record(dict(type="error", message=error)))
    finally:
        driver.close()
        summary = status_record(dict(type="summary", **driver.status(), error=error,
                                     transport_drops_packets=transport_drops))
        try:
            pending.put(summary, timeout=1.)
            pending.put(None, timeout=1.)
            writer.join(timeout=2.)
        except queue.Full:
            pass
    return 1 if error else 0


if __name__ == "__main__":
    raise SystemExit(main())
