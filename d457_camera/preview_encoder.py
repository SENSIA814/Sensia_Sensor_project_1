"""JPU JPEG with bounded process isolation; depth stays lossless PNG."""
from collections import Counter, deque
import os
from pathlib import Path
import select
import struct
import subprocess
import threading
import time

import cv2
import numpy as np

RESPONSE=struct.Struct('<4siII')
FRAME=struct.Struct('<4sI')
DEFAULT_HELPER=Path(__file__).with_name('native')/'build'/'preview_jpeg'
Y_FULL=np.clip(np.rint((np.arange(256)-16)*255/219),0,255).astype(np.uint8)
UV_FULL=np.clip(np.rint((np.arange(256)-128)*255/224+128),0,255).astype(np.uint8)


def nv12(image, encoding, use_opencl=False):
    """Return full-range NV12 for JPEG (not limited-range video NV12)."""
    h,w=image.shape[:2]
    if w%2 or h%2: raise ValueError('NV12 requires even dimensions')
    output=np.empty((h*3//2,w),np.uint8)
    if image.ndim==2:
        output[:h]=image
        output[h:]=128
        return output
    code=cv2.COLOR_RGB2YUV_I420 if encoding.lower()=='rgb8' else cv2.COLOR_BGR2YUV_I420
    source=cv2.UMat(image) if use_opencl else image
    planar=cv2.cvtColor(source,code)
    # OpenCV I420 is video-range; the JPU stores JPEG samples without expanding it.
    if use_opencl:
        y=cv2.LUT(cv2.UMat(planar,(0,0,w,h)),Y_FULL).get()
        chroma=cv2.LUT(cv2.UMat(planar,(0,h,w,h//2)),UV_FULL).get().reshape(-1)
    else:
        y=cv2.LUT(planar[:h],Y_FULL)
        chroma=cv2.LUT(planar[h:],UV_FULL).reshape(-1)
    output[:h]=y
    uv=output[h:].reshape(-1,2)
    uv[:,0]=chroma[:h*w//4]
    uv[:,1]=chroma[h*w//4:]
    return output


class JpegProcess:
    def __init__(self,width,height,quality=75,helper=DEFAULT_HELPER,command=None):
        self.width,self.height=width,height
        self.errors=deque(maxlen=12)
        self.process=subprocess.Popen(command or [str(helper),str(width),str(height),str(quality)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)
        self.reader=threading.Thread(target=self._stderr,daemon=True)
        self.reader.start()
        for stream in (self.process.stdin,self.process.stdout):os.set_blocking(stream.fileno(),False)
        try:self._response(time.monotonic()+3.,ready=True)
        except Exception:
            self.close();raise

    def _stderr(self):
        try:
            while True:
                chunk=self.process.stderr.read(4096)
                if not chunk:break
                self.errors.append(chunk.decode(errors='replace')[-2000:])
        except (OSError,ValueError):pass

    def _io(self,stream,value,deadline,writing=False):
        remaining=memoryview(value) if writing else bytearray()
        size=len(value) if writing else value
        fd=stream.fileno()
        while size:
            timeout=deadline-time.monotonic()
            if timeout<=0:raise TimeoutError('JPU helper timeout')
            ready=select.select([] if writing else [fd],[fd] if writing else [],[],timeout)
            if not any(ready):raise TimeoutError('JPU helper timeout')
            try:
                if writing:
                    n=os.write(fd,remaining)
                    remaining=remaining[n:]
                else:
                    data=os.read(fd,min(size,262144))
                    if not data:raise RuntimeError('JPU helper closed: '+''.join(self.errors)[-700:])
                    remaining.extend(data);n=len(data)
            except BlockingIOError:continue
            size-=n
        return None if writing else bytes(remaining)

    def _response(self,deadline,ready=False):
        magic,status,size,micros=RESPONSE.unpack(self._io(self.process.stdout,RESPONSE.size,deadline))
        if magic!=b'JPU1' or size>self.width*self.height*3+65536:raise ValueError('Invalid JPU response')
        if status:raise RuntimeError(f'JPU error {status}: '+''.join(self.errors)[-700:])
        if ready:
            if size:raise ValueError('Unexpected JPU startup payload')
            return b'',micros
        if size<4:raise ValueError('Empty JPU JPEG')
        data=self._io(self.process.stdout,size,deadline)
        if not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):raise ValueError('Invalid JPU JPEG')
        return data,micros

    def encode(self,frame):
        if frame.dtype!=np.uint8 or not frame.flags.c_contiguous or frame.nbytes!=self.width*self.height*3//2:
            raise ValueError('Incorrect JPU frame size/layout')
        deadline=time.monotonic()+1.5
        self._io(self.process.stdin,FRAME.pack(b'NV12',frame.nbytes),deadline,True)
        self._io(self.process.stdin,memoryview(frame).cast('B'),deadline,True)
        return self._response(deadline)

    def close(self):
        p=self.process
        if not p.stdin.closed:p.stdin.close()
        try:p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:p.wait(timeout=1)
            except subprocess.TimeoutExpired:p.kill();p.wait()
        self.reader.join(timeout=1)
        for stream in (p.stdout,p.stderr):stream.close()


class PreviewEncoder:
    def __init__(self,backend='auto',conversion='auto',helper=DEFAULT_HELPER):
        if backend not in ('auto','software','jpu'):raise ValueError('Invalid encoder backend')
        if conversion not in ('auto','cpu','opencl'):raise ValueError('Invalid conversion backend')
        self.backend,self.conversion,self.helper=backend,conversion,Path(helper)
        self.session=None;self.shape=None;self.failed=set();self.counts=Counter()
        self.last_error='';self.last_hardware_us=0
        self.conversions=Counter();self.opencl_available=None;self.opencl_device='';self.conversion_error=''

    def convert(self,image,encoding):
        h,w=image.shape[:2]
        use_gpu=image.ndim==3 and (self.conversion=='opencl' or (self.conversion=='auto' and w*h>=1280*720))
        if use_gpu and self.opencl_available is None:
            try:
                cv2.ocl.setUseOpenCL(True)
                device=cv2.ocl.Device_getDefault()
                self.opencl_available=cv2.ocl.useOpenCL() and bool(device.type() & cv2.ocl.Device_TYPE_GPU)
                if self.opencl_available:self.opencl_device=device.name()
                else:self.conversion_error='OpenCL GPU unavailable; using CPU conversion'
            except Exception as exc:
                self.opencl_available=False;self.conversion_error=str(exc)
        if use_gpu and self.opencl_available:
            try:
                frame=nv12(image,encoding,True)
                self.conversions['opencl']+=1
                return frame
            except Exception as exc:
                # Conversion failure must not disable a healthy hardware encoder.
                self.opencl_available=False;self.conversion_error=str(exc)
        self.conversions['cpu']+=1
        return nv12(image,encoding)

    def encode(self,image,encoding):
        kind=encoding.lower()
        if kind in ('16uc1','mono16'):
            ok,data=cv2.imencode('.png',np.ascontiguousarray(image,dtype=np.uint16),[cv2.IMWRITE_PNG_COMPRESSION,1])
            if not ok:raise RuntimeError('Depth PNG encode failed')
            self.counts['png']+=1
            return 'png',data.tobytes(),'lossless-png'
        h,w=image.shape[:2]
        key=(w,h)
        if self.backend!='software' and key not in self.failed and w%16==0 and h%2==0 and self.helper.is_file():
            try:
                if self.shape!=key:
                    self.close()
                    self.session=JpegProcess(w,h,helper=self.helper);self.shape=key
                frame=self.convert(image,encoding)
                data,self.last_hardware_us=self.session.encode(frame)
                self.counts['jpu']+=1
                return 'jpg',data,'jpu-jpeg'
            except Exception as exc:
                detail=str(exc);session=self.session
                self.failed.add(key);self.close()
                if session:detail+=' '+''.join(session.errors)[-700:]
                self.last_error=detail[-1000:]
                self.counts['fallbacks']+=1
        if kind=='rgb8':image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
        ok,data=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
        if not ok:raise RuntimeError('JPEG encode failed')
        self.counts['software']+=1
        return 'jpg',data.tobytes(),'software-jpeg'

    def status(self):
        return dict(requested=self.backend,conversion=self.conversion,counts=dict(self.counts),
                    helper_available=self.helper.is_file(),last_error=self.last_error,last_hardware_us=self.last_hardware_us,
                    conversion_counts=dict(self.conversions),opencl_device=self.opencl_device,conversion_error=self.conversion_error)

    def close(self):
        if self.session:self.session.close()
        self.session=None;self.shape=None
