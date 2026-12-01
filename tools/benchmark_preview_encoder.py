"""Run on S600: real codec verification and parent + helper CPU comparison."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import time

import cv2
import numpy as np
from d457_camera.preview_encoder import PreviewEncoder


def helper_cpu(encoder):
    if not encoder.session:
        return 0.
    import os
    fields = Path('/proc/%d/stat' % encoder.session.process.pid).read_text().rsplit(')',1)[1].split()
    return (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK')


def probe(width, height, backend, conversion, count=100, gray=False):
    cv2.setNumThreads(1)
    # Textured, deterministic scene plus full-range/channel-order reference patches.
    rng = np.random.default_rng(300)
    small = rng.integers(0,256,(height//16,width//16,3),dtype=np.uint8)
    frame = cv2.resize(small,(width,height),interpolation=cv2.INTER_LINEAR)
    patches = np.array([[0,0,0],[255,255,255],[255,0,0],[0,255,0],[0,0,255],[128,128,128]],np.uint8)
    for i,color in enumerate(patches):
        frame[:64,i*width//6:(i+1)*width//6] = color
    if gray:
        frame=cv2.cvtColor(frame,cv2.COLOR_RGB2GRAY)
    encoder=PreviewEncoder(backend,conversion)
    latencies=[]; selected=set(); failures=[]
    try:
        for _ in range(3): encoder.encode(frame,'mono8' if gray else 'rgb8')
        native_start=helper_cpu(encoder); parent_start=time.process_time()
        for i in range(count):
            # Change every frame to catch stuck or repeated output.
            frame[-32:]=30+int(i%2)*180
            begin=time.perf_counter()
            codec,data,used=encoder.encode(frame,'mono8' if gray else 'rgb8')
            latencies.append((time.perf_counter()-begin)*1000); selected.add(used)
            if i in (0,1,count-1):
                decoded=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_GRAYSCALE if gray else cv2.IMREAD_COLOR)
                if not gray: decoded=cv2.cvtColor(decoded,cv2.COLOR_BGR2RGB)
                if decoded.shape!=frame.shape or abs(float(decoded[-16:].mean())-(30+int(i%2)*180))>3:
                    failures.append('geometry/freshness')
        parent_ms=(time.process_time()-parent_start)*1000/count
        helper_ms=(helper_cpu(encoder)-native_start)*1000/count
        expected=frame[32,[int((i+.5)*width/6) for i in range(6)]]
        actual=decoded[32,[int((i+.5)*width/6) for i in range(6)]]
        patch_error=int(np.abs(actual.astype(int)-expected.astype(int)).max())
        if patch_error>4: failures.append('full-range/color order')
        error=np.mean((decoded[80:-40].astype(float)-frame[80:-40].astype(float))**2)
        psnr=float(10*np.log10(255**2/max(error,1e-10)))
        if psnr<28: failures.append('image quality')
        if backend=='jpu' and selected!={'jpu-jpeg'}: failures.append('hardware fell back')
        return dict(width=width,height=height,gray=gray,backend=backend,conversion=conversion,frames=count,
                    passed=not failures,failures=failures,used=sorted(selected),patch_error=patch_error,psnr_db=psnr,
                    latency_ms_mean=float(np.mean(latencies)),latency_ms_p95=float(np.percentile(latencies,95)),
                    parent_cpu_ms_per_frame=parent_ms,helper_cpu_ms_per_frame=helper_ms,
                    total_cpu_ms_per_frame=parent_ms+helper_ms,status=encoder.status())
    finally:
        encoder.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=Path('/tmp/preview_codec_validation.json'))
    args=parser.parse_args()
    sequential=[probe(w,h,backend,conversion) for w,h in ((640,480),(1280,720))
                for backend,conversion in (('software','cpu'),('jpu','cpu'),('jpu','opencl'))]
    with ProcessPoolExecutor(max_workers=5,mp_context=multiprocessing.get_context('spawn')) as pool:
        futures=[pool.submit(probe,w,h,'jpu','cpu',100,gray) for w,h,gray in
                 ((640,480,False),(640,480,True),(640,480,False),(1280,720,False),(1280,720,False))]
        concurrent=[future.result(timeout=60) for future in futures]
        futures=[pool.submit(probe,w,h,'jpu','auto',100,gray) for w,h,gray in
                 ((640,480,False),(640,480,True),(640,480,False),(1280,720,False),(1280,720,False))]
        concurrent_auto=[future.result(timeout=60) for future in futures]
    # A failed helper is reaped and preview continues in software, without touching the driver.
    encoder=PreviewEncoder('jpu','cpu')
    try:
        frame=np.zeros((480,640,3),np.uint8)
        assert encoder.encode(frame,'rgb8')[2]=='jpu-jpeg'
        child=encoder.session.process
        child.kill();child.wait(timeout=3)
        fallback=encoder.encode(frame,'rgb8')[2]=='software-jpeg' and encoder.session is None
        fallback=fallback and encoder.encode(frame,'rgb8')[2]=='software-jpeg' and encoder.counts['fallbacks']==1
    finally:encoder.close()
    report=dict(passed=all(r['passed'] for r in sequential+concurrent+concurrent_auto) and fallback,opencv=cv2.__version__,
                sequential=sequential,concurrent=concurrent,concurrent_auto=concurrent_auto,helper_crash_fallback=fallback,
                note='CPU includes encoder parent and helper; 3 sampled decodes included. No sensor service is stopped.')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1


if __name__=='__main__': raise SystemExit(main())
