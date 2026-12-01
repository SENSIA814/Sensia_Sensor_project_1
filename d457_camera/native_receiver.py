"""Bounded sampled snapshots from the subscription-only C++ ROS worker."""
import ctypes as C
import json
import os
from pathlib import Path
import struct
import threading

LIBRARY = Path(__file__).with_name('native')/'build/libpreview_receiver.so'
KINDS = {'sensor_msgs/msg/Image': 1, 'sensor_msgs/msg/PointCloud2': 2,
         'sensor_msgs/msg/CompressedImage': 3}


class NativeReceiver:
    backend='native-cpp'
    def __init__(self, library=LIBRARY):
        self.lock = threading.RLock()
        self.lib = C.CDLL(str(library))
        signatures = {
            'open': (C.c_void_p, []), 'close': (None, [C.c_void_p]),
            'error': (C.c_char_p, []), 'stats': (C.c_char_p, [C.c_void_p]),
            'subscribe': (C.c_int, [C.c_void_p, C.c_char_p, C.c_int]),
            'take': (C.c_void_p, [C.c_void_p, C.c_char_p, C.c_uint64, C.c_size_t, C.c_int]),
            'data': (C.c_void_p, [C.c_void_p]), 'size': (C.c_size_t, [C.c_void_p]),
            'free': (None, [C.c_void_p])}
        for name, (result, args) in signatures.items():
            f = getattr(self.lib, 'preview_'+name)
            f.restype, f.argtypes = result, args
        self.handle = self.lib.preview_open()
        if not self.handle: raise RuntimeError(self.error())

    def error(self):
        return (self.lib.preview_error() or b'').decode(errors='replace')

    def subscribe(self, topic, kind):
        with self.lock:
            if self.lib.preview_subscribe(self.handle, topic.encode(), KINDS[kind] if kind else 0):
                raise RuntimeError(self.error())

    def stats(self):
        with self.lock:
            raw = self.lib.preview_stats(self.handle)
            if raw is None: raise RuntimeError(self.error())
            return json.loads(raw)

    def take(self, topic, after=0, limit=18000, lidar=False):
        with self.lock:
            result = self.lib.preview_take(self.handle, topic.encode(), after, limit, lidar)
            if not result:
                if self.error(): raise ValueError(self.error())
                return None
            try:
                size = self.lib.preview_size(result)
                if size > 16*1024*1024+65540: raise ValueError('Native snapshot exceeds bound')
                raw = C.string_at(self.lib.preview_data(result), size)
                length, = struct.unpack_from('<I', raw)
                if length > 65536 or 4+length > size: raise ValueError('Invalid native header')
                return json.loads(raw[4:4+length]), raw[4+length:]
            finally:
                self.lib.preview_free(result)

    def close(self):
        with self.lock:
            if self.handle: self.lib.preview_close(self.handle)
            self.handle = None


def create_receiver(camera=None):
    mode = os.environ.get('S600_PREVIEW_RECEIVER', 'auto')
    if mode not in ('auto', 'native', 'python', 'intra'): raise ValueError('Invalid S600_PREVIEW_RECEIVER')
    if mode == 'python': return None, ''
    component_error=''
    if camera and camera.get('backend','realsense')=='realsense' and mode in ('auto','intra'):
        from .component_receiver import ComponentReceiver,socket_path
        if mode=='intra' or socket_path(camera['alias']).is_socket():
            try:return ComponentReceiver(camera['alias']),''
            except (OSError,ValueError,RuntimeError) as exc:
                if mode=='intra':raise
                component_error='Component fallback: '+str(exc)
    elif mode=='intra':raise ValueError('Intra-process receiver requires a RealSense camera')
    try: return NativeReceiver(), component_error
    except (OSError, RuntimeError) as exc:
        if mode == 'native': raise
        return None, str(exc)
