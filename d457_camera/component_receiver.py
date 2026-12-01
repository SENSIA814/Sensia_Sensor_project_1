"""Sample the C++ receiver composed into this camera's hardware-owner process."""
import json
import os
from pathlib import Path
import socket
import struct
import threading


def socket_path(alias):
    from realsense_multi.config import valid_alias
    return Path('/tmp')/('s600-preview-'+str(os.getuid()))/(valid_alias(alias)+'.sock')


class ComponentReceiver:
    backend='ros2-intra-process'

    def __init__(self, alias):
        self.lock=threading.RLock()
        self.socket=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.socket.settimeout(2.)
        try:
            self.socket.connect(str(socket_path(alias)))
            self.info,_=self.request(dict(op='hello'))
            if self.info.get('prefix')!='/camera/'+alias+'/':raise ValueError('Incorrect camera endpoint')
        except Exception:
            self.socket.close();raise

    def read(self,n):
        data=bytearray()
        while len(data)<n:
            chunk=self.socket.recv(min(262144,n-len(data)))
            if not chunk:raise ConnectionError('Camera preview component closed')
            data.extend(chunk)
        return bytes(data)

    def request(self,cmd):
        with self.lock:
            raw=json.dumps(cmd,separators=(',',':')).encode()
            if len(raw)>16384:raise ValueError('Oversized component command')
            self.socket.sendall(struct.pack('<I',len(raw))+raw)
            size,=struct.unpack('<I',self.read(4))
            if not 4<=size<=16*1024*1024+65540:raise ValueError('Invalid component response size')
            data=self.read(size);n,=struct.unpack_from('<I',data)
            if n>65536 or n+4>len(data):raise ValueError('Invalid component metadata size')
            header=json.loads(data[4:4+n])
            if 'rpc_error' in header:raise ValueError(header['rpc_error'])
            return header,data[4+n:]

    def subscribe(self,topic,kind):
        from .native_receiver import KINDS
        self.request(dict(op='subscribe',topic=topic,kind=KINDS[kind] if kind else 0))

    def stats(self):return self.request(dict(op='stats'))[0]['stats']

    def take(self,topic,after=0,limit=18000,lidar=False):
        if lidar:raise ValueError('Camera component does not process lidar')
        result=self.request(dict(op='take',topic=topic,after=after,limit=limit))
        return None if result[0].get('empty') else result

    def close(self):
        with self.lock:self.socket.close()
