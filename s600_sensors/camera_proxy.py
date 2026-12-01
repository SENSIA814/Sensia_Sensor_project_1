"""Latest-image Python facade backed by one local ROS subscription process.

IPC is a private inherited local socket, never exposed to the network. Pickled
ROS objects only cross between this parent and its own trusted Python child.
"""
from collections.abc import Mapping
import json
from multiprocessing.connection import Connection
import socket
import subprocess
import sys
import threading
import time
from d457_camera.wire import image_array, cloud_array


class Latest(Mapping):
    def __init__(self, camera):
        self.camera = camera

    def __iter__(self):
        return iter(self.camera.status()["keys"])

    def __len__(self):
        return len(self.camera.status()["keys"])

    def __contains__(self, key):
        return key in self.camera.status()["keys"]

    def __getitem__(self, key):
        return self.camera.request(dict(op="get", key=key))["message"]


class CameraProxy:
    def __init__(self, camera, streams):
        parent, child = socket.socketpair()
        self.lock = threading.RLock()
        self.pipe = Connection(parent.detach())
        self.process = None
        self.closed = False
        self.status_time = 0.
        self.status_cache = {}
        try:
            self.process = subprocess.Popen([sys.executable, "-u", "-m", "s600_sensors.camera_worker",
                "--fd", str(child.fileno()), "--camera", camera, "--streams", json.dumps(streams)],
                pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            child.close()
            hello = self.receive(timeout=15)
            self.camera, self.name = hello["camera"], hello["name"]
            self.latest = Latest(self)
        except Exception:
            self.destroy_node()
            raise
        finally:
            child.close()

    def receive(self, timeout=5):
        if not self.pipe.poll(timeout):
            raise TimeoutError("Camera subscription process did not reply")
        response = self.pipe.recv()
        if not response.get("ok"):
            if "missing" in response:
                raise KeyError(response["missing"])
            raise RuntimeError(response.get("error", "Camera worker failed"))
        return response

    def request(self, request):
        with self.lock:
            if self.closed or self.process.poll() is not None:
                raise RuntimeError("Camera subscription process exited")
            self.pipe.send(request)
            try:
                return self.receive()
            except (TimeoutError, EOFError, OSError):
                # Never let a delayed reply become the next request's result.
                self.destroy_node()
                raise

    def status(self, refresh=False):
        if refresh or time.monotonic()-self.status_time > .05:
            self.status_cache = self.request(dict(op="status"))
            self.status_time = time.monotonic()
        return self.status_cache

    @property
    def sequences(self):
        return self.status(refresh=True)["sequences"]

    def fresh(self, key="color/image_raw", max_age=.5):
        received = self.status().get("received", {}).get(key)
        return received is not None and time.monotonic()-received <= max_age

    def get_name(self):
        return self.name

    def image(self, name="color/image_raw"):
        return image_array(self.latest[name]).copy()

    def points(self, max_points=400000):
        return cloud_array(self.latest["depth/color/points"], max_points)

    def destroy_node(self):
        if self.closed:
            return
        self.closed = True
        if self.process and self.process.poll() is None:
            try:
                self.pipe.send(dict(op="quit"))
                if self.pipe.poll(1):
                    self.pipe.recv()
            except (OSError, EOFError):
                pass
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        self.pipe.close()
