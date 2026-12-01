import numpy as np
import pytest
from d457_camera.pc_cloud import CloudBuilder
from d457_camera.preview_policy import preview_streams


def info(w,h,k=None):
    return dict(width=w,height=h,distortion_model='plumb_bob',d=[0.]*5,
                k=k or [100.,0.,1.,0.,100.,1.,0.,0.,1.])


def test_deprojection_units_invalid_depth_and_cache():
    d=np.array([[1000,0,2000],[3000,4000,5000]],np.uint16)
    builder=CloudBuilder();p,meta=builder.build(d,info(3,2),limit=100)
    assert meta==dict(source_points=5,colored=False)
    np.testing.assert_allclose(p[:,:3],[[-.01,-.01,1.],[.02,-.02,2.],[-.03,0,3.],[0,0,4.],[.05,0,5.]],atol=1e-7)
    cached=builder.rays;builder.build(d,info(3,2),limit=100);assert builder.rays is cached
    builder.build(d,info(3,2,[200.,0.,1.,0.,200.,1.,0.,0.,1.]),limit=100);assert builder.rays is not cached


def test_projection_uses_extrinsics_and_bgr_to_rgb():
    d=np.full((3,3),1000,np.uint16);color=np.zeros((3,3,3),np.uint8)
    color[:]=[17,90,201]
    p,meta=CloudBuilder().build(d,info(3,3),100,color,info(3,3),dict(rotation=np.eye(3).ravel(order='F'),translation=[0,0,0]))
    assert meta['colored'];np.testing.assert_array_equal(p[:,3:],np.tile([201,90,17],(9,1)))


def test_bounds_calibration_and_limits():
    d=np.ones((20,20),np.uint16)
    p,_=CloudBuilder().build(d,info(20,20),100);assert len(p)<=100
    for bad in (dict(info(20,20),distortion_model='unknown'),dict(info(20,20),k=[0]*9),info(1,1)):
        with pytest.raises(ValueError):CloudBuilder().build(d,bad)
    p,meta=CloudBuilder().build(np.zeros((20,20),np.uint16),info(20,20));assert p.shape==(0,6) and meta['source_points']==0


def test_pc_cloud_subscription_does_not_request_board_cloud():
    caps=dict(color=True,depth=True,infra1=True,infra2=True)
    actual=preview_streams('cloud',caps,'pc')
    assert 'depth/color/points' not in actual and 'depth/image_rect_raw' in actual and 'color/image_raw' in actual


def test_worker_pairs_nearest_rgb_without_refreshing_old_depth(monkeypatch):
    from collections import deque
    from types import SimpleNamespace
    from d457_camera.app import Worker
    prefix='/camera/test/'
    depth=(dict(seq=1,stamp=10.,frame='depth'),np.full((3,3),1000,np.uint16),100.)
    near=(dict(seq=5,stamp=10.01),np.full((3,3,3),[17,90,201],np.uint8),100.01)
    far=(dict(seq=6,stamp=10.2),np.zeros((3,3,3),np.uint8),100.2)
    worker=SimpleNamespace(state=dict(namespace=prefix[:-1],preview=dict(cloud_backend='pc',mode='cloud',depth_scale_m=.001),
        details={prefix+'depth/camera_info':info(3,3),prefix+'color/camera_info':info(3,3),
                 prefix+'extrinsics/depth_to_color':dict(rotation=np.eye(3).ravel(order='F'),translation=[0,0,0])}),
        images={prefix+'depth/image_rect_raw':depth},cloud_colors=deque([near,far]),config={},
        cloud_builder=CloudBuilder(),last_pc_cloud=None,pc_cloud_error='')
    Worker.make_pc_cloud(worker,100.2)
    np.testing.assert_array_equal(worker.cloud[1][:,3:],np.tile([201,90,17],(9,1)))
    assert worker.cloud[2]==100. and worker.cloud[0]['stamp']==10.
    original=worker.cloud;Worker.make_pc_cloud(worker,103.)
    assert worker.cloud is original  # Repeated state packets cannot make stale depth look fresh.
    worker.images[prefix+'depth/image_rect_raw']=(dict(depth[0],stamp=20.),depth[1],103.)
    Worker.make_pc_cloud(worker,103.)
    assert worker.cloud[0]['stamp']==20.  # Same sequence after reconnect is a different frame.
