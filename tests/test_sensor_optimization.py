"""Transport integrity and identical filter integration at full sensor rate."""
from dataclasses import replace
import json
import struct
import cv2
import numpy as np
import pytest
from n300_imu.binary import encode, decode, HEADER
from n300_imu.protocol import Parser, Sample
from n300_imu.eskf import Estimator
from uvc_camera.mjpeg import jpeg_bytes, decode_rgb
from tests.test_n300_imu import KNOWN, sample_at


def test_binary_preserves_all_fields_and_integer_nanoseconds():
    source=replace(Parser().feed(KNOWN)[0],device_time_ms=0xffffffff,temperature_c=-128,pps_sync_stamp=65535)
    ns=1796112345678901234
    raw=encode(source,ns,ns+123456789,'n300_测试_rfu')
    got,stamp,received,frame=decode(memoryview(raw))
    assert got==source and stamp==ns and received==ns+123456789 and frame=='n300_测试_rfu'
    assert got.as_dict()==source.as_dict()


def test_binary_rejects_truncation_version_lengths_and_nan():
    raw=encode(sample_at(1),100,200,'n300')
    for bad in (raw[:-1],raw+b'?',b'bad!'+raw[4:],raw[:HEADER.size-1]):
        with pytest.raises(ValueError):decode(bad)
    bad=bytearray(raw);struct.pack_into('<d',bad,27,float('nan'))
    with pytest.raises(ValueError):decode(bad)


def test_sampled_details_leave_all_500hz_filter_states_identical():
    full,lean=Estimator(),Estimator()
    for i in range(1600):
        s=sample_at(i*2,gyro=(0.,0.,0. if i<1050 else 12.))
        wire=encode(s,10**18+i*2000000,10**18+i*2000000,'n300')
        decoded,_,_,_=decode(wire)
        a,b=full.update(s),lean.update(decoded,detailed=i%10==0)
        assert a['ready']==b['ready'] and a['quat_wxyz']==b['quat_wxyz']
        np.testing.assert_array_equal(full.filter.P,lean.filter.P)
        np.testing.assert_array_equal(full.filter.bias,lean.filter.bias)
        if i%10==0: assert a==b


def test_mjpeg_passthrough_is_byte_exact_and_rgb_has_original_dimensions():
    image=np.zeros((32,48,3),np.uint8);image[:]=(7,80,230)
    ok,encoded=cv2.imencode('.jpg',image);assert ok
    original=encoded.tobytes()
    captured=np.frombuffer(original+b'\0'*16,np.uint8).reshape(1,-1)
    assert jpeg_bytes(captured)==original
    np.testing.assert_array_equal(decode_rgb(original,48,32),cv2.cvtColor(cv2.imdecode(encoded,1),cv2.COLOR_BGR2RGB))
    with pytest.raises(ValueError):decode_rgb(original,640,480)
    with pytest.raises(ValueError):jpeg_bytes(np.zeros((32,48,3),np.uint8))
    with pytest.raises(ValueError):jpeg_bytes(captured[:,:10])
