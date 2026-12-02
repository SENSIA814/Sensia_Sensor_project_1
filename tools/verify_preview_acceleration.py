"""PC read-only Qt acceptance for demand-driven camera previews and JPU output."""
import argparse
import json
from pathlib import Path
import sys
import time
from PyQt5 import QtCore, QtWidgets
from d457_camera.app import STYLE
from d457_camera.preview_policy import preview_streams
from realsense_multi.app import Window


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=Path('diagnostics/s600_sensors/acceleration/gui'))
    parser.add_argument('--host',default='192.168.1.135')
    parser.add_argument('--user',default='sunrise')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    app=QtWidgets.QApplication(sys.argv);app.setStyle('Fusion');app.setStyleSheet(STYLE)
    window=Window(argparse.Namespace(host=args.host,user=args.user,screenshot=None,quit_after=0))
    window.show()
    steps=[('overview',None,0)]
    for alias,indices in (('head_d457',(0,1,2,3,4)),('chest_d430',(0,1)),
                          ('chassis_oak_d_pro',(0,1,2,3)),('left_wrist_rgb',(0,)),('right_wrist_rgb',(0,))):
        steps.extend((alias+'_'+str(i),alias,i) for i in indices)
    steps += [('n300',None,1),('mid360',None,2),('overview_restored',None,0)]
    result={'checks':{},'steps':{}}
    current=None;started=time.monotonic();settled=None

    def check():
        nonlocal current,started,settled
        try:
            now=time.monotonic()
            if current is None:
                if len(window.panes)!=5:
                    if now-started>30:raise TimeoutError('Five cameras did not connect: '+window.error.text())
                    return
                if not steps:
                    result['passed']=all(result['checks'].values())
                    finish();return
                current=steps.pop(0);started=now;settled=None
                name,alias,index=current
                if alias:
                    pane=window.panes[alias];pane.tabs.setCurrentIndex(index);window.tabs.setCurrentWidget(pane)
                else:window.tabs.setCurrentIndex(index)
            name,alias,index=current
            ready=True;statuses={}
            for camera,pane in window.panes.items():
                state=pane.state;preview=state.get('preview',{})
                mode=pane.preview_mode();topics=preview_streams(mode,pane.camera['capabilities'],preview.get('cloud_backend','board'))
                prefix=pane.prefix
                heavy={t[len(prefix):] for t in preview.get('subscriptions',[]) if
                    state.get('topics',{}).get(t,[''])[0] in ('sensor_msgs/msg/Image','sensor_msgs/msg/PointCloud2','sensor_msgs/msg/Imu')}
                available={t for t in topics if prefix+t in state.get('topics',{})}
                valid=preview.get('mode')==mode and heavy==available and bool(available)
                rates=state.get('rates',{})
                valid=valid and all(rates.get(prefix+t,{}).get('age',99)<1 for t in available)
                if pane.camera['capabilities'].get('color'):
                    image=pane.images.get(prefix+'color/image_raw')
                    requested=preview.get('rgb_codec','jpeg')
                    expected_encoder=('camera-mjpeg-passthrough' if pane.camera.get('backend')=='uvc' else 'jpu-jpeg')
                    if requested in ('h264','h265') or (requested=='auto' and pane.camera.get('backend')!='uvc'):
                        expected_encoder='vpu-'+('h264' if requested=='auto' else requested)
                    valid=valid and image is not None and image[0].get('encoder')==expected_encoder and now-image[2]<2
                    if requested=='auto' and pane.camera.get('backend')=='uvc':
                        # Even during topic discovery, auto must avoid wrist video transcoding.
                        valid=valid and not any(preview.get('video',{}).get('counts',{}).values())
                    if image is not None and image[0].get('width',0)>=1280 and expected_encoder=='jpu-jpeg':
                        encoder=preview.get('encoder',{})
                        valid=valid and encoder.get('conversion_counts',{}).get('opencl',0)>0 and bool(encoder.get('opencl_device'))
                if mode=='images' and pane.camera['capabilities'].get('depth'):
                    depth=pane.images.get(prefix+'depth/image_rect_raw')
                    valid=valid and depth is not None and depth[1].dtype.name=='uint16' and now-depth[2]<2
                if mode=='cloud':valid=valid and pane.cloud is not None and len(pane.cloud[1])>100 and now-pane.cloud[2]<2
                if mode=='aligned':
                    depth=pane.images.get(prefix+'aligned_depth_to_color/image_raw')
                    valid=valid and depth is not None and depth[1].dtype.name=='uint16' and now-depth[2]<2
                ready=ready and bool(valid)
                statuses[camera]=dict(valid=bool(valid),preview=preview,heavy=sorted(heavy),expected=sorted(available),rates=rates)
            ready=ready and window.sensors.fresh('n300','sample') and window.sensors.fresh('mid360','points')
            if ready:
                if settled is None:settled=now
                if now-settled<1:return
                result['checks'][name]=True;result['steps'][name]=statuses
                window.grab().save(str(args.output/(name+'.png')))
                print(name+': passed',flush=True);current=None
            elif now-started>20:
                result['checks'][name]=False;result['steps'][name]=statuses
                window.grab().save(str(args.output/(name+'_failed.png')))
                raise TimeoutError('Preview did not settle: '+name)
            else:settled=None
        except Exception as exc:
            result['passed']=False;result['error']=str(exc);finish()

    def finish():
        timer.stop();window.tabs.setCurrentIndex(0)
        (args.output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps(dict(passed=result.get('passed'),checks=result['checks'],error=result.get('error')),ensure_ascii=False),flush=True)
        window.close()

    timer=QtCore.QTimer();timer.timeout.connect(check);timer.start(250)
    app.exec_()
    return 0 if result.get('passed') else 1


if __name__=='__main__':raise SystemExit(main())
