"""One socket owner for command, point cloud, IMU and status data."""

from dataclasses import dataclass, asdict
import ipaddress
import select
import socket
import struct
import time

from .protocol import (ProtocolError, pack_command, parse_command, parse_data,
                       pack_parameters, parse_parameters, host_endpoint, discovery_info)


@dataclass
class Config:
    lidar_ip: str
    host_ip: str
    command_port: int = 56100
    host_command_port: int = 56101
    push_port: int = 56201
    point_port: int = 56301
    imu_port: int = 56401
    allow_zero_point_crc: bool = False

    def __post_init__(self):
        for ip in (self.lidar_ip, self.host_ip):
            addr = ipaddress.IPv4Address(ip)
            if addr.is_unspecified or addr.is_multicast or int(addr) == 0xFFFFFFFF:
                raise ValueError("Use explicit unicast IPv4 addresses")
        ports = [self.host_command_port, self.push_port, self.point_port, self.imu_port]
        if any(not 1 <= p <= 65535 for p in ports+[self.command_port]) or len(set(ports)) != 4:
            raise ValueError("UDP ports must be distinct and in 1..65535")


def discover(interface=None, timeout=2., source_ip="0.0.0.0"):
    """Linux IP_PKTINFO selects the cable NIC without changing IP/routes.

    Bind INADDR_ANY: MID-360 discovery ACKs are broadcast, even when the
    sensor has a different subnet from the host. No privileged socket needed.
    """
    devices = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.bind(("0.0.0.0", 0))
        packet = pack_command(0, 1)
        deadline = time.monotonic()+timeout
        next_send = 0.
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                if interface:
                    info = struct.pack("=I4s4s", socket.if_nametoindex(interface),
                                       socket.inet_aton(source_ip), b"\0"*4)
                    sock.sendmsg([packet], [(socket.IPPROTO_IP, 8, info)], 0, ("255.255.255.255", 56000))
                else:
                    sock.sendto(packet, ("255.255.255.255", 56000))
                next_send = now+.5
            ready, _, _ = select.select([sock], [], [], min(.1, max(0, deadline-now)))
            if not ready:
                continue
            raw, address = sock.recvfrom(2048)
            try:
                response = parse_command(raw)
                if response.sequence != 1:
                    continue
                info = discovery_info(response)
                info.update(reply_ip=address[0], interface=interface)
                devices[info["serial"]] = info
            except ProtocolError:
                continue
    return list(devices.values())


class Driver:
    """Call open/configure, then poll from ONE acquisition thread.

    poll returns (kind, value); data values are immutable DataPacket instances.
    No ROS imports, no SDK shared libraries, no GUI, no implicit network setup.
    """
    def __init__(self, config):
        self.config = config
        self.sockets = {}
        self.sequence = 0
        self.stats = dict(point_packets=0, points=0, imu_packets=0, imu_samples=0,
                          point_packets_without_crc=0,
                          invalid_packets=0, foreign_packets=0, socket_drops=0,
                          timestamp_reversals=0, counter_discontinuities=0)
        self.last_point = self.last_imu = None
        self.last_timestamps = {}
        self.last_counter = None
        self.parameters = {}
        self.last_error = ""
        self.configured = False
        self.original = {}
        self._socket_drops = {}

    def open(self):
        try:
            for name, port in (("command", self.config.host_command_port),
                               ("push", self.config.push_port), ("point", self.config.point_port),
                               ("imu", self.config.imu_port)):
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sockets[name] = sock
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4*1024*1024)
                try:
                    sock.setsockopt(socket.SOL_SOCKET, 40, 1)  # Linux SO_RXQ_OVFL
                except OSError:
                    pass
                # Exclusive bind: simultaneous GUI / ROS acquisition fails visibly.
                sock.bind((self.config.host_ip, port))
                sock.setblocking(False)
        except Exception:
            self.close()
            raise
        return self

    def request(self, command, payload, timeout=.7, retries=3):
        sock = self.sockets["command"]
        self.sequence = (self.sequence+1) & 0xFFFFFFFF
        seq = self.sequence
        packet = pack_command(command, seq, payload)
        for _ in range(retries):
            sock.sendto(packet, (self.config.lidar_ip, self.config.command_port))
            deadline = time.monotonic()+timeout
            while time.monotonic() < deadline:
                ready, _, _ = select.select([sock], [], [], max(0, deadline-time.monotonic()))
                if not ready:
                    break
                raw, peer = sock.recvfrom(2048)
                if peer != (self.config.lidar_ip, self.config.command_port):
                    continue
                try:
                    reply = parse_command(raw)
                except ProtocolError:
                    self.stats["invalid_packets"] += 1
                    continue
                if (reply.sequence, reply.command, reply.kind, reply.sender) == (seq, command, 1, 1):
                    return reply.payload
        raise TimeoutError(f"MID360 command 0x{command:04x} timed out ({self.config.lidar_ip})")

    def query(self, keys):
        payload = struct.pack("<HH", len(keys), 0)+struct.pack("<"+"H"*len(keys), *keys)
        values = parse_parameters(self.request(0x0101, payload), response=True)
        self.parameters.update(values)
        return values

    def set_parameters(self, values):
        reply = self.request(0x0100, pack_parameters(values))
        if len(reply) != 3 or reply[0] != 0:
            raise ProtocolError("MID360 rejected configuration: "+reply.hex())

    def configure(self):
        c = self.config
        values = {0x0000: b"\x01", 0x0005: host_endpoint(c.host_ip, c.push_port, 56200),
                  0x0006: host_endpoint(c.host_ip, c.point_port, 56300),
                  0x0007: host_endpoint(c.host_ip, c.imu_port, 56400), 0x001C: b"\x01"}
        # Save runtime settings to restore on a normal disconnect. No IP/firmware writes.
        self.original = self.query(list(values)+[0x001A])
        if not all(k in self.original for k in [*values, 0x001A]):
            raise ProtocolError("Incomplete initial configuration query")
        self.configured = True  # even a partially accepted write must be restored
        self.set_parameters(values)
        actual = self.query(list(values))
        if any(actual.get(k) != v for k, v in values.items()):
            raise ProtocolError("Configuration readback mismatch")
        self.set_parameters({0x001A: b"\x01"})  # work_tgt_mode: sampling
        self.query([0x8000, 0x8002, 0x8006, 0x800E])

    def poll(self, timeout=.1):
        out = []
        receive = {s: name for name, s in self.sockets.items() if name != "command"}
        ready, _, _ = select.select(list(receive), [], [], timeout)
        for sock in ready:
            name = receive[sock]
            for _ in range(256):  # fairness across point / IMU / push sockets
                try:
                    raw, ancillary, flags, peer = sock.recvmsg(65536, 128)
                except BlockingIOError:
                    break
                wall, mono = time.time_ns(), time.monotonic_ns()
                for level, kind, data in ancillary:
                    if level == socket.SOL_SOCKET and kind == 40 and len(data) >= 4:
                        dropped, = struct.unpack_from("=I", data)
                        previous = self._socket_drops.get(name, 0)
                        self.stats["socket_drops"] += (dropped-previous) & 0xFFFFFFFF
                        self._socket_drops[name] = dropped
                expected_port = {"point": 56300, "imu": 56400, "push": 56200}[name]
                if peer != (self.config.lidar_ip, expected_port):
                    self.stats["foreign_packets"] += 1
                    continue
                try:
                    if flags & socket.MSG_TRUNC:
                        raise ProtocolError("Truncated UDP datagram")
                    if name == "push":
                        cmd = parse_command(raw)
                        if cmd.command != 0x0102 or cmd.sender != 1:
                            raise ProtocolError("Unexpected status push")
                        values = parse_parameters(cmd.payload)
                        self.parameters.update(values)
                        out.append(("status", values))
                        continue
                    p = parse_data(raw, wall, mono, allow_zero_point_crc=self.config.allow_zero_point_crc)
                    if (name == "imu") != (p.data_type == 0):
                        raise ProtocolError("Data type/port mismatch")
                    if p.data_type == 0:
                        list(p.imu())  # reject non-finite IMU measurements
                    old = self.last_timestamps.get(name)
                    if old is not None and old[0] == p.time_type and p.timestamp_ns < old[1]:
                        self.stats["timestamp_reversals"] += 1
                    self.last_timestamps[name] = (p.time_type, p.timestamp_ns)
                    if name == "point":
                        # Not labelled 'lost': reset/reorder also causes discontinuities.
                        if self.last_counter is not None and p.udp_counter != (self.last_counter+1) % 65536 and p.udp_counter != 0:
                            self.stats["counter_discontinuities"] += 1
                        self.last_counter = p.udp_counter
                        self.stats["point_packets"] += 1
                        if not p.crc_verified:
                            self.stats["point_packets_without_crc"] += 1
                        self.stats["points"] += p.count
                        self.last_point = mono
                    else:
                        self.stats["imu_packets"] += 1
                        self.stats["imu_samples"] += p.count
                        self.last_imu = mono
                    out.append((name, p))
                except ProtocolError as exc:
                    self.stats["invalid_packets"] += 1
                    self.last_error = str(exc)
        return out

    def status(self):
        now = time.monotonic_ns()
        return dict(self.stats, config=asdict(self.config), last_error=self.last_error,
                    point_age_s=None if self.last_point is None else (now-self.last_point)/1e9,
                    imu_age_s=None if self.last_imu is None else (now-self.last_imu)/1e9,
                    parameters={f"0x{k:04x}": v.hex() for k, v in self.parameters.items()})

    def close(self):
        if self.configured and self.original and "command" in self.sockets:
            try:
                self.set_parameters(self.original)
            except Exception as exc:
                self.last_error = "Restore failed: "+str(exc)
        self.configured = False
        for sock in self.sockets.values():
            sock.close()
        self.sockets.clear()
