"""S600/local Linux serial reader and ESKF producer (JSON Lines on stdout)."""

import argparse
import base64
import fcntl
import glob
import json
import os
import select
import signal
import sys
import termios
import time

from .protocol import Parser
from .timing import LinkTiming

DEFAULT_DEVICE = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B030614-if00"
DEFAULT_BAUD = 921600


class SerialPort:
    """Linux raw 8N1. No serial writes, reset, baud commands or DTR toggles."""

    def __init__(self, path, baud):
        speed = getattr(termios, "B"+str(baud), None)
        if speed is None:
            raise ValueError(f"Unsupported baud rate: {baud}")
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.original = None
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.original = termios.tcgetattr(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[:4] = [0, 0, termios.CS8 | termios.CLOCAL | termios.CREAD, 0]
            attrs[4:6] = [speed, speed]
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            try:
                if self.original is not None:
                    termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
            except (OSError, termios.error):
                pass
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None


def emit(event):
    print(json.dumps(event, ensure_ascii=False, separators=(",", ":"), allow_nan=False), flush=True)


def run(args):
    from .eskf import Estimator
    from .comparison import Comparison
    parser, estimator, comparison, timing = Parser(), Estimator(), Comparison(), LinkTiming()
    device = args.device
    if device == "auto":
        devices = sorted(glob.glob("/dev/serial/by-id/*"))
        if len(devices) != 1:
            raise RuntimeError(f"需要明确指定 --device；候选串口：{devices}")
        device = devices[0]
    port = SerialPort(device, args.baud)
    start = last_valid = last_status = time.monotonic()
    stop = False
    def on_signal(*_):
        nonlocal stop
        stop = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)
    emit(dict(type="hello", device=device, baud=args.baud, pid=os.getpid(),
              protocol="HI91", algorithm="ESKF / AHRS EKF / Suh-IKF", sensor_frame="RFU",
              expected_rate_hz=500, algorithm_location="S600" if not args.device.startswith("/tmp/") else "local",
              euler_order="ZXY / Rz(yaw) Rx(pitch) Ry(roll)", yaw_reference="startup relative",
              device_commands_sent=0))
    command_buffer = b""
    try:
        while not stop:
            now = time.monotonic()
            if args.duration and now-start >= args.duration:
                break
            readable = [port.fd] + ([sys.stdin.fileno()] if args.stdio_control else [])
            ready, _, _ = select.select(readable, [], [], .1)
            if args.stdio_control and sys.stdin.fileno() in ready:
                part = os.read(sys.stdin.fileno(), 4096)
                if not part:
                    break
                command_buffer += part
                if len(command_buffer)>8192:
                    raise RuntimeError("Control input too long")
                while b"\n" in command_buffer:
                    line, command_buffer = command_buffer.split(b"\n",1)
                    command = json.loads(line)
                    if command.get("op") == "quit":
                        stop = True
                    elif command.get("op") == "recalibrate":
                        estimator = Estimator()
                        comparison = Comparison()
                        emit(dict(type="recalibrate", message="重新静置初始化，Yaw 归零"))
                    elif command.get("op") == "marker":
                        emit(dict(type="marker", phase=str(command.get("phase", ""))[:80],
                                  message=str(command.get("message", ""))[:300],
                                  elapsed_s=estimator.elapsed, device_time_ms=estimator.last_stamp,
                                  receive_monotonic_ns=time.monotonic_ns()))
            if stop:
                break
            if port.fd in ready:
                chunk = os.read(port.fd, 65536)
                if not chunk:
                    raise RuntimeError("IMU 串口已断开")
                receive_ns = time.monotonic_ns()
                emit(dict(type="raw", receive_monotonic_ns=receive_ns,
                          data_b64=base64.b64encode(chunk).decode("ascii")))
                for sample in parser.feed(chunk):
                    last_valid = time.monotonic()
                    link = timing.observe(sample.device_time_ms, receive_ns)
                    step_start = time.perf_counter_ns()
                    event = estimator.update(sample)
                    if event is not None:
                        comparison.update(event, estimator.filter)
                        event.update(link)
                        event["processing_us"] = (time.perf_counter_ns()-step_start)/1000
                        event["receive_monotonic_ns"] = receive_ns
                        emit(event)
            now = time.monotonic()
            if now-last_status >= 1:
                emit(dict(type="status", stats=parser.stats.copy(),
                          uptime_s=now-start, last_sample_age_s=now-last_valid,
                          missing_samples=timing.missing,
                          receive_lag_max_ms=timing.maximum_lag_ms))
                last_status = now
            if now-last_valid > 4:
                raise RuntimeError("4 秒内无有效 HI91 数据，请检查设备、波特率和输出协议；"+str(parser.stats))
    finally:
        port.close()
    emit(dict(type="summary", stats=parser.stats, duration_s=time.monotonic()-start,
              ready=estimator.ready, time_resets=estimator.resets, duplicates=estimator.duplicates,
              missing_samples=timing.missing, irregular_intervals=timing.irregular,
              receive_lag_max_ms=timing.maximum_lag_ms,
              comparison_mean_us=comparison.total_us/max(1, comparison.count),
              comparison_max_us=comparison.max_us, algorithm_faults=comparison.faults,
              device_commands_sent=0))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", default=DEFAULT_DEVICE)
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    p.add_argument("--duration", type=float, default=0.)
    p.add_argument("--stdio-control", action="store_true")
    args = p.parse_args()
    try:
        run(args)
    except BrokenPipeError:
        return
    except Exception as exc:
        emit(dict(type="error", message=f"{type(exc).__name__}: {exc}"))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
