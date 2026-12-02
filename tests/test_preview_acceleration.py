import cv2
import numpy as np
import pytest
from d457_camera.preview_policy import preview_streams, wants_topic
from d457_camera.preview_encoder import PreviewEncoder, nv12

CAPS=dict.fromkeys(('color','depth','infra1','infra2','gyro','accel'),True)
PREFIX='/camera/head_d457/'


def test_preview_budget_reduces_backlog_and_recovers_with_bounds():
    from d457_camera.preview_budget import PreviewBudget
    budget=PreviewBudget(8,1024*1024)
    assert budget.observe(512*1024)==2.
    assert budget.observe(512*1024,write_seconds=1.5,backlogged=True)==1.
    for _ in range(300):budget.observe(16*1024)
    assert budget.rate==8 and budget.reductions>0


def test_overview_subscribes_only_its_visible_image_and_lightweight_health():
    assert preview_streams('summary',CAPS)=={'color/image_raw'}
    assert wants_topic(PREFIX+'color/image_raw','sensor_msgs/msg/Image',PREFIX,'summary',CAPS)
    for name,kind in [('depth/color/points','PointCloud2'),('depth/image_rect_raw','Image'),
                      ('infra1/image_rect_raw','Image'),('imu','Imu')]:
        assert not wants_topic(PREFIX+name,'sensor_msgs/msg/'+kind,PREFIX,'summary',CAPS)
    assert wants_topic('/diagnostics','diagnostic_msgs/msg/DiagnosticArray',PREFIX,'summary',CAPS)
    assert not wants_topic('/camera/other/color/image_raw','sensor_msgs/msg/Image',PREFIX,'all',CAPS)


def test_pages_request_distinct_streams_and_depth_only_camera_has_no_color():
    assert preview_streams('images',CAPS)=={'color/image_raw','depth/image_rect_raw',
        'infra1/image_rect_raw','infra2/image_rect_raw'}
    assert preview_streams('cloud',CAPS)=={'color/image_raw','depth/color/points'}
    assert 'aligned_depth_to_color/image_raw' in preview_streams('aligned',CAPS)
    assert 'gyro/sample' in preview_streams('imu',CAPS)
    assert preview_streams('summary',{'depth':True})=={'depth/image_rect_raw'}
    assert preview_streams('summary',{'color':True})=={'color/image_raw'}
    assert not wants_topic(PREFIX+'color/metadata','std_msgs/msg/String',PREFIX,'summary',CAPS)
    assert wants_topic(PREFIX+'color/metadata','std_msgs/msg/String',PREFIX,'info',CAPS)
    with pytest.raises(ValueError):preview_streams('execute',CAPS)


def test_optional_registered_streams_control_preview_selection():
    caps=dict(CAPS, pointcloud=False, aligned_depth=False, combined_imu=False)
    for mode in ("cloud", "aligned"):
        assert preview_streams(mode,caps)=={"color/image_raw"}
    assert preview_streams("imu",caps)=={"color/image_raw","gyro/sample","accel/sample"}
    caps["pointcloud"]=True
    assert preview_streams("cloud",caps,cloud_backend="pc")=={"color/image_raw","depth/image_rect_raw"}


def test_lossless_depth_does_not_use_jpu_or_lose_u16_values():
    source=np.array([[0,1,255,256,1024,65535],[19,40000,5000,999,230,8]],dtype='>u2')
    encoder=PreviewEncoder('jpu')
    codec,data,backend=encoder.encode(source,'16UC1')
    assert codec=='png' and backend=='lossless-png'
    decoded=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_UNCHANGED)
    np.testing.assert_array_equal(decoded,source)
    assert encoder.session is None


def test_unavailable_jpu_keeps_preview_available(tmp_path):
    frame=np.zeros((48,64,3),np.uint8);frame[:,:,0]=220
    encoder=PreviewEncoder(helper=tmp_path/'missing')
    codec,data,backend=encoder.encode(frame,'rgb8')
    image=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
    assert codec=='jpg' and backend=='software-jpeg'
    assert image[:,:,2].mean()>210 and image[:,:,0].mean()<10
    assert not encoder.status()['helper_available']


def test_nv12_conversion_respects_rgb_order_and_strided_inputs():
    rgb=np.zeros((48,128,3),np.uint8);rgb[:,:,0]=255
    rgb=rgb[:,::2]
    yuv=nv12(rgb,'rgb8')
    assert yuv.flags.c_contiguous and yuv.shape==(72,64)
    # JPEG uses full-range YCbCr. Verify against OpenCV's independent full-range transform.
    reference=cv2.cvtColor(np.ascontiguousarray(rgb),cv2.COLOR_RGB2YCrCb)
    assert abs(float(yuv[:48].mean())-float(reference[:,:,0].mean()))<=2
    assert abs(float(yuv[48:,::2].mean())-float(reference[:,:,2].mean()))<=2
    assert abs(float(yuv[48:,1::2].mean())-float(reference[:,:,1].mean()))<=2
    with pytest.raises(ValueError):nv12(np.zeros((3,5,3),np.uint8),'rgb8')


def test_bad_jpu_handshake_falls_back_once_without_leaking_child(tmp_path):
    helper=tmp_path/'broken'
    helper.write_text('#!/usr/bin/env python3\nimport sys\nsys.stdout.buffer.write(b"bad protocol!!!\\n")\nsys.stdout.flush()\n')
    helper.chmod(0o755)
    encoder=PreviewEncoder(helper=helper)
    for _ in range(2):
        assert encoder.encode(np.zeros((48,64,3),np.uint8),'rgb8')[2]=='software-jpeg'
    assert encoder.session is None and encoder.counts['fallbacks']==1 and encoder.last_error


def test_opencl_failure_keeps_cpu_conversion_available(monkeypatch):
    from d457_camera import preview_encoder
    original=preview_encoder.nv12
    attempted=[]
    def conversion(image,encoding,use_opencl=False):
        attempted.append(use_opencl)
        if use_opencl:raise RuntimeError('GPU context lost')
        return original(image,encoding)
    monkeypatch.setattr(preview_encoder,'nv12',conversion)
    encoder=PreviewEncoder(conversion='auto');encoder.opencl_available=True
    image=np.zeros((720,1280,3),np.uint8)
    assert encoder.convert(image,'rgb8').shape==(1080,1280)
    encoder.convert(image,'rgb8')
    assert attempted==[True,False,False] and encoder.conversion_error=='GPU context lost'
    assert not encoder.failed


def test_snapshot_does_not_export_hidden_stale_frames(tmp_path,monkeypatch):
    import json
    import time
    from types import SimpleNamespace
    from d457_camera import app
    monkeypatch.setattr(app,'__file__',str(tmp_path/'d457_camera/app.py'))
    now=time.monotonic();prefix='/camera/test/'
    frame=np.array([[0,40000],[1000,65535]],np.uint16)
    window=SimpleNamespace(images={prefix+'depth/image_rect_raw':({'stamp':100.},frame,now),
                                  prefix+'color/image_raw':({'stamp':90.},np.zeros((2,2,3),np.uint8),now-10)},
                           cloud=({'stamp':90.},np.zeros((1,6)),now-10),state={},hello={},
                           alias='test',prefix=prefix,log=lambda _:None)
    app.Window.snapshot(window)
    folder=next((tmp_path/'diagnostics/realsense_multi/snapshots/test').iterdir())
    manifest=json.loads((folder/'freshness.json').read_text())
    assert manifest[prefix+'depth/image_rect_raw']['included']
    assert not manifest[prefix+'color/image_raw']['included'] and not manifest['preview_cloud']['included']
    assert not (folder/'color_image_raw.png').exists() and not (folder/'preview_cloud.ply').exists()
    np.testing.assert_array_equal(cv2.imread(str(folder/'depth_image_rect_raw.png'),cv2.IMREAD_UNCHANGED),frame)
