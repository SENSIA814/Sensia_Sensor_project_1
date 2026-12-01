"""Exercise real DDS -> C++ -> Python snapshots on an isolated ROS domain."""
from array import array
import json
import struct
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage, PointCloud2, PointField
from d457_camera.native_receiver import NativeReceiver
from d457_camera.wire import image_array, cloud_array
from s600_sensors.cloud import preview_points
from types import SimpleNamespace


def main():
    rclpy.init();node=Node('preview_receiver_verification');receiver=NativeReceiver()
    checks={};publications=[]
    def check(name,msg,validate,lidar=False,limit=3):
        topic='/preview_test/'+name
        kind='sensor_msgs/msg/'+type(msg).__name__
        receiver.subscribe(topic,kind)
        pub=node.create_publisher(type(msg),topic,qos_profile_sensor_data);publications.append(pub)
        deadline=time.monotonic()+5
        result=None
        while time.monotonic()<deadline:
            pub.publish(msg);time.sleep(.03)
            result=receiver.take(topic,limit=limit,lidar=lidar)
            if result:break
        assert result, name+' timed out'
        validate(*result)
        seq=result[0]['seq']
        receiver.subscribe(topic,None);receiver.subscribe(topic,kind)
        deadline=time.monotonic()+5;resumed=None
        while time.monotonic()<deadline:
            pub.publish(msg);time.sleep(.03)
            resumed=receiver.take(topic,seq,limit=limit,lidar=lidar)
            if resumed:break
        assert resumed and resumed[0]['seq']>seq,'Resubscription sequence stalled'
        checks[name]=True
    try:
        image=Image(width=2,height=2,encoding='16UC1',step=6,is_bigendian=1,
            data=array('B',struct.pack('>6H',1000,2500,999,3000,0,999)))
        image.header.frame_id='frame_depth';image.header.stamp.sec=123;image.header.stamp.nanosec=987654321
        def depth(h,p):
            assert h['stamp_ns']==123987654321 and h['frame']=='frame_depth'
            np.testing.assert_array_equal(image_array(SimpleNamespace(**h,data=p)),image_array(image))
        check('depth_padding',image,depth)
        for big in (False,True):
            order='>' if big else '<'
            fields=[PointField(name=n,offset=o,datatype=d,count=1) for n,o,d in
                [('z',0,7),('rgb',4,7),('x',8,7),('y',12,7),('intensity',16,2)]]
            raw=b''.join(struct.pack(order+'fIffB3x',z,0x12abef,x,y,intensity)+b'pad!'
                for x,y,z,intensity in [(1.,-.5,2.,128),(2.,1.,-1.,255),(3.,2.,float('nan'),0),(4.,3.,4.,30)])
            msg=PointCloud2(height=4,width=1,point_step=20,row_step=24,is_bigendian=big,fields=fields,data=array('B',raw))
            def camera(h,p):np.testing.assert_array_equal(np.frombuffer(p,'<f4').reshape(-1,6),cloud_array(msg,4))
            def lidar(h,p):np.testing.assert_array_equal(np.frombuffer(p,'<f4').reshape(-1,4),preview_points(msg,4))
            check('cloud_camera_'+str(big),msg,camera,limit=4)
            check('cloud_lidar_'+str(big),msg,lidar,lidar=True,limit=4)
            # Actual compacted NEON cloud: row_step advertises unused tail
            # padding, while data contains exactly the accessible points.
            msg.height=1;msg.width=1;msg.row_step=1000;msg.data=array('B',raw[:20])
            check('cloud_compacted_tail_'+str(big),msg,camera)
            msg.width=2
            topic='/preview_test/cloud_compacted_tail_'+str(big)
            publications[-1].publish(msg);time.sleep(.1)
            try:receiver.take(topic,limit=3)
            except ValueError:checks['truncated_cloud_'+str(big)]=True
            else:raise AssertionError('Truncated real point bytes accepted')
        ok,jpeg=cv2.imencode('.jpg',np.full((32,48,3),(10,90,220),np.uint8));assert ok
        msg=CompressedImage(format='rgb8; jpeg compressed bgr8',data=array('B',jpeg.tobytes()))
        def passthrough(h,p):assert h['width']==48 and h['height']==32 and p==jpeg.tobytes()
        check('jpeg_exact',msg,passthrough)
        print(json.dumps(dict(passed=True,checks=checks,rates=receiver.stats())))
    finally:
        receiver.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
