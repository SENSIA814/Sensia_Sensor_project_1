"""Preserve camera JPEG bytes; decode only for consumers of the RGB topic."""
import cv2
import numpy as np


def jpeg_bytes(frame):
    if frame.dtype!=np.uint8 or frame.ndim!=2 or frame.shape[0]!=1:
        raise ValueError('V4L2 did not supply an undecoded MJPEG buffer')
    raw=frame.tobytes()
    if len(raw)<4 or not raw.startswith(b'\xff\xd8'):
        raise ValueError('Invalid camera JPEG SOI')
    # V4L2 buffers may have alignment bytes after EOI. Do not strip JPEG data.
    end=raw.rfind(b'\xff\xd9')
    if end<2: raise ValueError('Truncated camera JPEG')
    return raw[:end+2]


def decode_rgb(raw, width, height):
    bgr=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
    if bgr is None or bgr.shape!=(height,width,3): raise ValueError('Invalid MJPEG dimensions/decode')
    return cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
