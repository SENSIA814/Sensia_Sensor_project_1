"""ROS-free single-owner HI91 acquisition with a dedicated serial reader."""
from dataclasses import dataclass
import os
import queue
import select
import threading
import time

from .protocol import Parser
from .stream import DEFAULT_BAUD, DEFAULT_DEVICE, SerialPort
from .timing import LinkTiming


@dataclass(frozen=True)
class Measurement:
    sample: object
    receive_time_ns: int
    receive_monotonic_ns: int


class Driver:
    """Use directly only when n300-imu.service is stopped; otherwise subscribe.

    poll() returns a list of Measurement objects. Full queues discard oldest
    samples and count every discard. No device configuration commands are sent.
    """
    def __init__(self, device=DEFAULT_DEVICE, baud=DEFAULT_BAUD, capacity=2000):
        if not 16 <= capacity <= 10000:
            raise ValueError("capacity must be in 16..10000")
        self.device, self.baud = device, baud
        self.pending = queue.Queue(capacity)
        self.parser, self.timing = Parser(), LinkTiming()
        self.stop = threading.Event()
        self.thread = self.port = None
        self.error = ""
        self.queue_drops = 0
        self.last_receive = None

    def open(self):
        if self.port is not None:
            raise RuntimeError("Driver is already open")
        self.stop.clear()
        self.error = ""
        self.port = SerialPort(self.device, self.baud)
        self.thread = threading.Thread(target=self._read, name="n300-reader", daemon=True)
        self.thread.start()
        return self

    def _read(self):
        last_valid = time.monotonic()
        try:
            while not self.stop.is_set():
                if select.select([self.port.fd], [], [], .1)[0]:
                    data = os.read(self.port.fd, 4096)
                    mono, wall = time.monotonic_ns(), time.time_ns()
                    if not data:
                        raise RuntimeError("N300 serial disconnected")
                    for sample in self.parser.feed(data):
                        self.last_receive = last_valid = time.monotonic()
                        self.timing.observe(sample.device_time_ms, mono)
                        item = Measurement(sample, wall, mono)
                        try:
                            self.pending.put_nowait(item)
                        except queue.Full:
                            try:
                                self.pending.get_nowait()
                                self.queue_drops += 1
                            except queue.Empty:
                                pass
                            self.pending.put_nowait(item)
                if time.monotonic() - last_valid > 4:
                    raise RuntimeError("N300: no valid HI91 samples for 4 seconds")
        except Exception as exc:
            self.error = str(exc)

    def poll(self, timeout=.02, limit=256):
        if self.error:
            raise RuntimeError(self.error)
        if limit < 1:
            raise ValueError("limit must be positive")
        try:
            result = [self.pending.get(timeout=timeout)]
        except queue.Empty:
            return []
        while len(result) < limit:
            try:
                result.append(self.pending.get_nowait())
            except queue.Empty:
                break
        return result

    def status(self):
        return dict(device=self.device, baud=self.baud, stats=dict(self.parser.stats),
                    queue_depth=self.pending.qsize(), queue_drops=self.queue_drops,
                    age_s=None if self.last_receive is None else time.monotonic()-self.last_receive,
                    missing_samples=self.timing.missing, clock_resets=self.timing.resets,
                    duplicates=self.timing.duplicates, error=self.error, device_commands_sent=0)

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        if self.port:
            self.port.close()
            self.port = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *_):
        self.close()
