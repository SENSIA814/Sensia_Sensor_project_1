"""PC stream decoder with epoch/sequence checks and IDR recovery after drops."""
import ctypes as C
from pathlib import Path
import numpy as np

LIBRARY=Path(__file__).with_name('native')/'build/libvideo_decode.so'


def load_library(path=LIBRARY):
    lib=C.CDLL(str(path))
    signatures={'open':(C.c_void_p,[C.c_int]),'close':(None,[C.c_void_p]),'error':(C.c_char_p,[])}
    for suffix,(result,args) in signatures.items():
        f=getattr(lib,'preview_video_decode_'+suffix);f.restype=result;f.argtypes=args
    lib.preview_video_decode.restype=C.c_int
    lib.preview_video_decode.argtypes=[C.c_void_p,C.c_char_p,C.c_size_t,C.c_int64,C.c_int,C.c_int,C.c_void_p,C.c_size_t]
    return lib


def available():
    try:load_library();return True
    except OSError:return False


class VideoDecoder:
    def __init__(self):
        self.lib=load_library();self.handle=None;self.epoch=None;self.sequence=0;self.codec=None
        self.waiting=True;self.drops=0

    def decode(self,header,payload):
        codec=header['codec'];epoch=header['video_epoch'];sequence=header['video_seq'];keyframe=header['keyframe']
        if codec not in ('h264','h265') or type(sequence) is not int or sequence<1 or not isinstance(epoch,str) or not 1<=len(epoch)<=128 or type(keyframe) is not bool:
            raise ValueError('Invalid video stream metadata')
        w,h=header['width'],header['height']
        if type(w) is not int or type(h) is not int or not 1<=w<=4096 or not 1<=h<=2160:raise ValueError('Invalid video image dimensions')
        reset=self.epoch!=epoch or self.codec!=codec or sequence!=self.sequence+1
        if reset:
            if self.epoch==epoch:self.drops+=1
            self.close();self.epoch=epoch;self.codec=codec;self.waiting=True
        self.sequence=sequence
        if self.waiting and not keyframe:return None
        if not self.handle:
            self.handle=self.lib.preview_video_decode_open(264 if codec=='h264' else 265)
            if not self.handle:raise RuntimeError(self.lib.preview_video_decode_error().decode())
        out=np.empty((h,w,3),np.uint8)
        result=self.lib.preview_video_decode(self.handle,payload,len(payload),sequence,w,h,out.ctypes.data,out.nbytes)
        if result<0:
            self.close();self.waiting=True;raise ValueError(self.lib.preview_video_decode_error().decode())
        if not result:return None
        self.waiting=False;return out

    def close(self):
        if self.handle:self.lib.preview_video_decode_close(self.handle)
        self.handle=None
