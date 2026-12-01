"""Display-only cloud construction on PC; authoritative ROS clouds stay on S600."""
import math
import cv2
import numpy as np


def calibration(info,width,height):
    if not isinstance(info,dict) or info.get('width')!=width or info.get('height')!=height:
        raise ValueError('CameraInfo dimensions do not match image')
    k=np.asarray(info.get('k',[]),dtype=np.float64)
    d=np.asarray(info.get('d',[]),dtype=np.float64)
    if k.size!=9 or not np.isfinite(k).all() or k[0]<=0 or k[4]<=0 or not np.isfinite(d).all():
        raise ValueError('Invalid camera calibration')
    if info.get('distortion_model') not in ('plumb_bob','rational_polynomial') or d.size not in (0,4,5,8,12,14):
        raise ValueError('Unsupported camera distortion model')
    return k.reshape(3,3),d


class CloudBuilder:
    def __init__(self):self.key=None;self.rays=None

    def build(self,depth,info,limit=18000,color=None,color_info=None,extrinsics=None,scale=.001):
        if depth.dtype!=np.uint16 or depth.ndim!=2:raise ValueError('Cloud needs lossless uint16 depth')
        if not 100<=limit<=100000 or not math.isfinite(scale) or not 0<scale<=.1:raise ValueError('Invalid cloud limit/depth scale')
        height,width=depth.shape;k,d=calibration(info,width,height)
        key=(width,height,tuple(k.ravel()),tuple(d))
        if key!=self.key:
            y,x=np.indices((height,width),dtype=np.float32)
            if not np.any(d):
                rays=np.column_stack(((x.ravel()-np.float32(k[0,2]))/np.float32(k[0,0]),
                                      (y.ravel()-np.float32(k[1,2]))/np.float32(k[1,1]),np.ones(width*height,np.float32)))
            else:
                uv=np.column_stack((x.ravel(),y.ravel())).reshape(-1,1,2)
                xy=cv2.undistortPoints(uv,k,d).reshape(-1,2)
                rays=np.column_stack((xy,np.ones(len(xy),np.float32)))
            self.rays=rays.astype(np.float32);self.key=key
        valid=np.flatnonzero(depth.ravel())
        chosen=valid[::max(1,(len(valid)+limit-1)//limit)]
        xyz=self.rays[chosen]*(depth.ravel()[chosen].astype(np.float32)*np.float32(scale))[:,None]
        rgb=np.tile(np.array([70,190,230],np.float32),(len(xyz),1))
        colored=False
        if color is not None and color_info is not None and extrinsics is not None and len(xyz):
            ch,cw=color.shape[:2];ck,cd=calibration(color_info,cw,ch)
            r=np.asarray(extrinsics.get('rotation',[]),dtype=np.float64)
            t=np.asarray(extrinsics.get('translation',[]),dtype=np.float64)
            if r.size!=9 or t.size!=3 or not np.isfinite(r).all() or not np.isfinite(t).all():raise ValueError('Invalid depth/color extrinsics')
            r=r.reshape(3,3,order='F')  # librealsense Extrinsics message is column-major.
            if not np.allclose(r.T@r,np.eye(3),atol=1e-4) or np.linalg.det(r)<.99:raise ValueError('Invalid extrinsic rotation')
            transformed=xyz@r.T+t
            uv,_=cv2.projectPoints(xyz.astype(np.float64),cv2.Rodrigues(r)[0],t,ck,cd)
            uv=uv.reshape(-1,2);finite=np.isfinite(uv).all(axis=1)
            pixel=np.zeros_like(uv,dtype=np.int64);pixel[finite]=np.floor(uv[finite]+.5).astype(np.int64)
            keep=finite&(transformed[:,2]>0)&(pixel[:,0]>=0)&(pixel[:,0]<cw)&(pixel[:,1]>=0)&(pixel[:,1]<ch)
            # PC image cache is BGR, as returned by JPEG/video decoding.
            rgb[keep]=color[pixel[keep,1],pixel[keep,0],:3][:,::-1];colored=bool(keep.any())
        return np.column_stack((xyz,rgb)).astype('<f4'),dict(source_points=len(valid),colored=colored)
