"""Small stdio SSH transport; uploads only this IMU's Python source."""

import hashlib
import io
import json
from pathlib import Path
import re
import select
import shlex
import subprocess
import zipfile

from .stream import DEFAULT_DEVICE, DEFAULT_BAUD
from .pipeline import Pipeline


def agent_payload():
    output = io.BytesIO()
    root = Path(__file__).parent
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ("__init__.py", "protocol.py", "stream.py", "timing.py", "raw_stream.py"):
            z.writestr("n300_imu/"+name, (root/name).read_bytes())
        z.writestr("__main__.py", "from n300_imu.raw_stream import main\nmain()\n")
    return output.getvalue()


class Transport:
    def __init__(self, host="192.168.1.135", user="sunrise", device=DEFAULT_DEVICE,
                 baud=DEFAULT_BAUD, local=False, separate_processing=False):
        self.host, self.user, self.device, self.baud = host, user, device, baud
        self.local = local
        self.separate_processing = separate_processing
        self.process = None
        self.buffer = b""
        self.stderr = b""
        self.eof = False
        self.pipeline = Pipeline()

    def connect(self):
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.:-]{0,252}", self.host):
            raise ValueError("Invalid SSH hostname")
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,63}", self.user):
            raise ValueError("Invalid SSH username")
        opts = ["--device", self.device, "--baud", str(self.baud), "--stdio-control"]
        if self.separate_processing:
            import sys, os
            command=[sys.executable,"-u","-m","n300_imu.relay","--host",self.host,"--user",self.user,
                     "--device",self.device,"--baud",str(self.baud)]
            if self.local:command.append("--local")
            env=dict(os.environ,OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",MKL_NUM_THREADS="1")
            self.process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                          stderr=subprocess.PIPE,bufsize=0,env=env)
            return
        if self.local:
            import sys
            command = [sys.executable, "-u", "-m", "n300_imu.raw_stream", *opts]
        else:
            ssh = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
                   "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=3",
                   "-o", "ServerAliveCountMax=2"]
            if (self.host, self.user) == ("192.168.1.135", "sunrise"):
                for path in ("/tmp/openarm_s600_console_control", "/tmp/openarm_s600_ssh_control", "/tmp/ht_s600_ssh_control"):
                    if Path(path).is_socket():
                        ssh += ["-S", path]
                        break
            ssh.append(self.user+"@"+self.host)
            payload = agent_payload()
            name = "agent_"+hashlib.sha256(payload).hexdigest()[:16]+".pyz"
            code = ("from pathlib import Path; import sys,os; "
                    "p=Path.home()/'.cache/n300_imu'; p.mkdir(parents=True,exist_ok=True); "
                    "os.chmod(p,0o700); "
                    f"q=p/{name!r}; q.write_bytes(sys.stdin.buffer.read()); q.chmod(0o600)")
            result = subprocess.run(ssh+["python3 -c "+shlex.quote(code)], input=payload,
                                    capture_output=True, timeout=18)
            if result.returncode:
                raise RuntimeError("SSH 连接失败，请先在终端登录 S600："+result.stderr.decode(errors="replace"))
            remote = "exec python3 -u \"$HOME/.cache/n300_imu/"+name+'" '+shlex.join(opts)
            command = ssh+[remote]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, bufsize=0)

    def poll(self, timeout=.1):
        p = self.process
        if p is None or self.eof:
            return []
        ready, _, _ = select.select([p.stdout, p.stderr], [], [], timeout)
        for stream in ready:
            import os
            part = os.read(stream.fileno(), 65536)
            if stream is p.stdout:
                self.buffer += part
                if not part:
                    self.eof = True
            else:
                self.stderr = (self.stderr+part)[-8192:]
        if len(self.buffer)>2_000_000:
            raise RuntimeError("IMU transport buffer overflow")
        out = []
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            if line:
                event=json.loads(line)
                if not self.separate_processing:event=self.pipeline.process(event)
                if event is not None:out.append(event)
        return out

    def send(self, message):
        if self.process and self.process.poll() is None:
            self.process.stdin.write((json.dumps(message)+"\n").encode())
            self.process.stdin.flush()

    def close(self):
        p = self.process
        if p is not None and p.poll() is None:
            try:
                self.send({"op":"quit"})
                p.stdin.close()
                p.wait(timeout=3)
            except (OSError, subprocess.TimeoutExpired):
                p.terminate()
                try:
                    p.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    p.kill(); p.wait()
        if p:
            for f in (p.stdin, p.stdout, p.stderr):
                if f and not f.closed:
                    f.close()
