"""Verify actual ROS intra-process delivery and bounded local RPC without hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
from d457_camera.component_receiver import ComponentReceiver
from d457_camera.wire import image_array
from types import SimpleNamespace


def main():
    root=Path(__file__).resolve().parents[1]
    proc=subprocess.Popen([str(root/'d457_camera/native/build/receiver/composition_probe')],
        stdout=subprocess.PIPE,stderr=subprocess.PIPE,env={**os.environ,'ROS_DOMAIN_ID':'188','RCUTILS_LOGGING_USE_STDOUT':'0'})
    receiver=None;checks={}
    try:
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            if proc.poll() is not None:raise RuntimeError(proc.stderr.read().decode())
            try:receiver=ComponentReceiver('composition_probe');break
            except OSError:time.sleep(.1)
        assert receiver,'Component did not start'
        topic='/camera/composition_probe/depth/image_rect_raw'
        receiver.subscribe(topic,'sensor_msgs/msg/Image')
        time.sleep(.5)
        meta,payload=receiver.take(topic)
        np.testing.assert_array_equal(image_array(SimpleNamespace(**meta,data=payload)),[[1000,2000],[3000,4000]])
        stats=receiver.stats()[topic]
        assert stats['intra_process_count']==stats['count'] and stats['count']>20,stats
        checks['actual_intra_process_delivery']=True
        checks['image_integrity']=True
        try:receiver.subscribe('/camera/other/color/image_raw','sensor_msgs/msg/Image')
        except ValueError:checks['cross_camera_rejected']=True
        else:raise AssertionError('Cross-camera access accepted')
        receiver.subscribe(topic,None);receiver.subscribe(topic,'sensor_msgs/msg/Image');time.sleep(.1)
        assert receiver.take(topic,meta['seq']);checks['resubscription_sequence']=True
        resubscribed=receiver.stats()[topic]
        assert resubscribed['count']==resubscribed['intra_process_count']>stats['count']
        checks['resubscription_intra_counter']=True
        receiver.close();receiver=ComponentReceiver('composition_probe')
        assert receiver.stats()=={};checks['disconnect_releases_subscriptions']=True
        print(json.dumps(dict(passed=True,checks=checks,stats=stats,pid=receiver.info['pid'])))
    finally:
        if receiver:receiver.close()
        proc.send_signal(signal.SIGINT)
        try:proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.communicate();raise
        assert proc.returncode==0,proc.returncode


if __name__=='__main__':main()
