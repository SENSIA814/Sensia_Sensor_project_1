"""Hardware VPU correctness, temporal recovery and PC decoder compatibility."""
import argparse
import json
import os
from pathlib import Path
import time
import cv2
import numpy as np
from d457_camera.video_encoder import VideoEncoder
from d457_camera.video_decoder import VideoDecoder
from d457_camera.wire import packet,Decoder


def pattern(width,height,index):
    x=np.arange(width,dtype=np.uint16)[None,:];y=np.arange(height,dtype=np.uint16)[:,None]
    image=np.empty((height,width,3),np.uint8)
    image[:,:,0]=(x*150//width+30);image[:,:,1]=(y*170//height+20);image[:,:,2]=180
    left=(index*17)%(width-100);image[height//3:height//3+80,left:left+100]=[30,60,230]
    return image


def verify_packets(path):
    wire=Decoder();packets=wire.feed(path.read_bytes());wire.finish()
    full,recovery=VideoDecoder(),VideoDecoder();errors=[];recover_at=None;missing=[]
    try:
        for header,payload in packets:
            i=header['index'];reference=pattern(header['width'],header['height'],i)
            got=full.decode(header,payload)
            if got is None:raise AssertionError('Unexpected decoder buffering')
            errors.append(float(np.abs(got.astype(np.int16)-reference.astype(np.int16)).mean()))
            assert errors[-1]<8,(i,errors[-1])
            if i in (5,6):continue
            recovered=recovery.decode(header,payload)
            if i>6:
                if recovered is None:missing.append(i)
                elif recover_at is None:recover_at=i
            if recovered is not None:np.testing.assert_array_equal(recovered,got)
        assert recover_at is not None and recover_at<=12,(recover_at,missing)
        return dict(frames=len(packets),mean_absolute_pixel_error=float(np.mean(errors)),max_mean_pixel_error=max(errors),
            recovery_index_after_dropping_5_6=recover_at,skipped_until_idr=missing)
    finally:full.close();recovery.close()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--decode-only',action='store_true');args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    results={}
    if args.decode_only:
        paths=sorted(args.output.glob('*.wire'))
        assert len(paths)==4,'Expected both codecs at both resolutions'
        for path in paths:results[path.stem]=verify_packets(path)
    else:
        for codec in ('h264','h265'):
            for width,height in ((640,480),(1280,720)):
                key=f'{codec}_{width}x{height}';encoder=VideoEncoder();sizes=[];jpeg_sizes=[];micros=[];packets=[];keyframes=[];devices=[]
                try:
                    for i in range(24):
                        frame=pattern(width,height,i)
                        if i==13:encoder.request_keyframe()
                        value=encoder.encode(frame,'bgr8',codec)
                        assert value is not None,encoder.status()
                        kind,payload,backend,extra=value
                        if i==0:
                            for p in Path(f'/proc/{encoder.session.process.pid}/fd').iterdir():
                                try:
                                    target=os.readlink(p)
                                    if target.startswith('/dev/'):devices.append(target)
                                except OSError:pass
                        if extra['keyframe']:keyframes.append(i)
                        if i==13:assert extra['keyframe'],'Forced IDR was not honored'
                        header=dict(type='image',codec=kind,width=width,height=height,index=i,encoder=backend,**extra)
                        packets.append(packet(header,payload));sizes.append(len(payload));micros.append(encoder.micros)
                        ok,jpeg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,75]);assert ok;jpeg_sizes.append(jpeg.nbytes)
                    path=args.output/(key+'.wire');path.write_bytes(b''.join(packets))
                    result=verify_packets(path)
                    result.update(video_bytes_mean=float(np.mean(sizes)),jpeg75_bytes_mean=float(np.mean(jpeg_sizes)),
                        hardware_us_mean=float(np.mean(micros)),keyframes=keyframes,encoder=encoder.status(),devices=sorted(set(devices)))
                    assert any('vpu' in name.lower() for name in devices),devices
                    results[key]=result
                finally:encoder.close()
        encoder=VideoEncoder()
        try:
            frame=pattern(640,480,0);assert encoder.encode(frame,'bgr8')
            encoder.session.process.kill();encoder.session.process.wait()
            start=time.monotonic();assert encoder.encode(frame,'bgr8') is None
            assert time.monotonic()-start<3 and encoder.status()['last_error']
            results['helper_failure_fallback']=dict(passed=True,seconds=time.monotonic()-start)
        finally:encoder.close()
    output=args.output/('pc_decode_result.json' if args.decode_only else 'result.json')
    output.write_text(json.dumps(dict(passed=True,results=results),indent=2))
    print(json.dumps(dict(passed=True,results=results)))


if __name__=='__main__':main()
