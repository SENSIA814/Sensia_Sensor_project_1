"""S600-only VPU sessions; software/JPU JPEG remains an explicit fallback."""
from collections import Counter
from pathlib import Path
import struct
import time
import uuid
import cv2
import numpy as np
from .preview_encoder import JpegProcess

HELPER=Path(__file__).with_name('native')/'build/preview_video'
RESPONSE=struct.Struct('<4siIII')


def video_nv12(image,encoding):
    h,w=image.shape[:2]
    if image.dtype!=np.uint8 or image.shape!=(h,w,3) or h%2 or w%2:raise ValueError('Video needs even RGB dimensions')
    code=cv2.COLOR_RGB2YUV_I420 if encoding.lower()=='rgb8' else cv2.COLOR_BGR2YUV_I420
    planar=cv2.cvtColor(image,code);output=np.empty((h*3//2,w),np.uint8)
    output[:h]=planar[:h];chroma=planar[h:].reshape(-1);uv=output[h:].reshape(-1,2)
    uv[:,0]=chroma[:h*w//4];uv[:,1]=chroma[h*w//4:]
    return output


class VideoProcess(JpegProcess):
    def __init__(self,w,h,codec='h264',fps=8,qp=28,helper=HELPER):
        super().__init__(w,h,helper=helper,command=[str(helper),str(w),str(h),codec,str(fps),str(qp)])

    def _response(self,deadline,ready=False):
        magic,status,size,micros,flags=RESPONSE.unpack(self._io(self.process.stdout,RESPONSE.size,deadline))
        if magic!=b'VPU1' or size>self.width*self.height*3+65536:raise ValueError('Invalid VPU response')
        if status:raise RuntimeError(f'VPU error {status}: '+''.join(self.errors)[-700:])
        if ready:
            if size:raise ValueError('Unexpected VPU startup payload')
            return b'',micros,False
        if size<5:raise ValueError('Empty VPU access unit')
        return self._io(self.process.stdout,size,deadline),micros,bool(flags&1)

    def encode(self,frame,force=False):
        if frame.dtype!=np.uint8 or not frame.flags.c_contiguous or frame.nbytes!=self.width*self.height*3//2:raise ValueError('Invalid NV12 frame')
        deadline=time.monotonic()+1.5
        self._io(self.process.stdin,struct.pack('<4sII',b'NV12',frame.nbytes,int(force)),deadline,True)
        self._io(self.process.stdin,memoryview(frame).cast('B'),deadline,True)
        return self._response(deadline)


class VideoEncoder:
    def __init__(self,helper=HELPER):
        self.helper=Path(helper);self.session=None;self.key=None;self.failed=set();self.counts=Counter()
        self.error='';self.epoch='';self.sequence=0;self.force=False;self.micros=0

    def encode(self,image,encoding,codec='h264'):
        h,w=image.shape[:2];key=(w,h,codec)
        if codec not in ('h264','h265'):raise ValueError('Invalid video codec')
        if key in self.failed:return None
        try:
            if self.key!=key:
                self.close();self.session=VideoProcess(w,h,codec,helper=self.helper);self.key=key
                self.epoch=uuid.uuid4().hex;self.sequence=0;self.force=False
            data,self.micros,keyframe=self.session.encode(video_nv12(image,encoding),self.force)
            self.force=False;self.sequence+=1;self.counts[codec]+=1
            if self.sequence==1 and not keyframe:raise ValueError('VPU stream did not start with an IDR')
            return codec,data,'vpu-'+codec,dict(video_epoch=self.epoch,video_seq=self.sequence,keyframe=keyframe)
        except Exception as exc:
            self.error=str(exc);self.failed.add(key);self.counts['fallbacks']+=1;self.close();return None

    def request_keyframe(self):self.force=True
    def status(self):return dict(counts=dict(self.counts),last_error=self.error,helper_available=self.helper.is_file(),last_hardware_us=self.micros)
    def close(self):
        if self.session:self.session.close()
        self.session=None;self.key=None
