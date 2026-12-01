"""PC SSH transport. Verified host keys, reusable sessions, versioned source upload."""
import hashlib
import io
import os
from pathlib import Path
import re
import select
import shlex
import subprocess
import zipfile

from .wire import Decoder

DEFAULT_HOST = "192.168.1.135"
DEFAULT_USER = "sunrise"


def ssh_args(host=DEFAULT_HOST, user=DEFAULT_USER):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.:-]{0,252}", host):
        raise ValueError("Invalid SSH hostname")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,63}", user):
        raise ValueError("Invalid SSH username")
    args = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2"]
    if (host, user) == (DEFAULT_HOST, DEFAULT_USER):
        for name in ("mid360_s600_control", "openarm_s600_console_control",
                     "openarm_s600_ssh_control", "ht_s600_ssh_control"):
            path = "/tmp/"+name
            if Path(path).is_socket():
                check = subprocess.run(["ssh", "-S", path, "-O", "check", user+"@"+host],
                                       capture_output=True, timeout=3)
                if check.returncode == 0:
                    args += ["-S", path]
                    break
    return args+[user+"@"+host]


def deploy_agent(ssh, entry="stream"):
    if entry not in ("stream", "probe"):
        raise ValueError("Unknown agent entry")
    output = io.BytesIO()
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ("__init__.py", "protocol.py", "driver.py", "wire.py", "stream.py", "probe.py"):
            z.writestr("mid360_lidar/"+name, Path(__file__).with_name(name).read_bytes())
        z.writestr("__main__.py", f"from mid360_lidar.{entry} import main\nraise SystemExit(main())\n")
    data = output.getvalue()
    name = "agent_"+hashlib.sha256(data).hexdigest()[:16]+".pyz"
    code = ("from pathlib import Path; import sys; "
            "p=Path.home()/'.cache/mid360_lidar'; p.mkdir(parents=True,exist_ok=True); "
            "p.chmod(0o700); "
            f"q=p/{name!r}; q.write_bytes(sys.stdin.buffer.read()); q.chmod(0o600)")
    result = subprocess.run(ssh+["python3 -c "+shlex.quote(code)], input=data,
                            capture_output=True, timeout=20)
    if result.returncode:
        raise RuntimeError("SSH 上传失败："+result.stderr.decode(errors="replace"))
    return '"$HOME/.cache/mid360_lidar/'+name+'"'


class Transport:
    def __init__(self, lidar_ip, host_ip, host=DEFAULT_HOST, user=DEFAULT_USER,
                 local=False, duration=0., passive=False, allow_zero_point_crc=False):
        self.lidar_ip, self.host_ip = lidar_ip, host_ip
        self.host, self.user, self.local = host, user, local
        self.duration, self.passive = duration, passive
        self.allow_zero_point_crc = allow_zero_point_crc
        self.process = None
        self.decoder = Decoder()
        self.stderr = b""
        self.eof = False
        self.byte_count = 0
        self.record_file = None

    def connect(self):
        options = ["--lidar-ip", self.lidar_ip, "--host-ip", self.host_ip,
                   "--duration", str(self.duration), "--stdio-control"]
        if self.passive:
            options.append("--passive")
        if self.allow_zero_point_crc:
            options.append("--allow-zero-point-crc")
        if self.local:
            import sys
            command = [sys.executable, "-u", "-m", "mid360_lidar.stream", *options]
        else:
            ssh = ssh_args(self.host, self.user)
            remote = deploy_agent(ssh)
            command = ssh+["exec python3 -u "+remote+" "+shlex.join(options)]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, bufsize=0)

    def poll(self, timeout=.1):
        if self.eof or self.process is None:
            return []
        p = self.process
        ready, _, _ = select.select([p.stdout, p.stderr], [], [], timeout)
        records = []
        for stream in ready:
            chunk = os.read(stream.fileno(), 262144)
            if stream is p.stderr:
                self.stderr = (self.stderr+chunk)[-8192:]
            elif not chunk:
                self.eof = True
                self.decoder.finish()
            else:
                self.byte_count += len(chunk)
                if self.record_file:
                    self.record_file.write(chunk)
                records.extend(self.decoder.feed(chunk))
        return records

    def stop(self):
        if self.process and self.process.poll() is None and not self.process.stdin.closed:
            try:
                self.process.stdin.write(b"quit\n")
                self.process.stdin.close()
            except OSError:
                pass

    def close(self):
        p = self.process
        if p is None:
            return
        self.stop()
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        for stream in (p.stdin, p.stdout, p.stderr):
            if stream and not stream.closed:
                stream.close()
