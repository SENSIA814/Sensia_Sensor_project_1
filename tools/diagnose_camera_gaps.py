"""Compare a small independent IR/depth reader with the all-stream stress reader."""
import argparse
import json
from pathlib import Path
import time


def main():
    import rclpy
    from realsense_multi.client import CameraClient
    from realsense_multi.config import resolve
    from realsense_multi.streams import acquisition_rates, active_config
    from s600_sensors.continuity import Continuity
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', default='chassis_oak_d_pro')
    parser.add_argument('--seconds', type=float, default=180)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    camera = resolve(args.camera)
    rates = acquisition_rates(camera, active_config(camera))
    names = {key: hz for key, hz in rates.items() if key.endswith('/image_rect_raw')}
    if not names:
        parser.error('The selected camera does not provide depth or stereo images')
    if camera.get('backend', 'realsense') == 'realsense':
        names.update({key.replace('image_rect_raw', 'metadata'): hz for key, hz in names.items()})
    node = CameraClient(args.camera, streams=names)
    stats = {name: Continuity(.5, hz) for name, hz in names.items()}
    metadata = {}
    warm = time.monotonic()
    last_save = warm
    original = node._receive

    def receive(key, msg):
        original(key, msg)
        if key not in stats or time.monotonic()-warm < 10:
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        stats[key].observe(time.monotonic(), stamp)
        if key.endswith('metadata'):
            metadata[key] = json.loads(msg.json_data)

    node._receive = receive
    try:
        while time.monotonic()-warm < args.seconds+10:
            node.poll(.005)
            now = time.monotonic()
            for tracker in stats.values():
                tracker.check(now)
            if now-last_save >= 5:
                args.output.parent.mkdir(parents=True, exist_ok=True)
                data = dict(duration_s=now-warm-10, streams={key:t.snapshot(now) for key,t in stats.items()},
                            latest_metadata=metadata)
                temp=args.output.with_suffix('.tmp')
                temp.write_text(json.dumps(data, indent=2));temp.replace(args.output)
                last_save=now
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    main()
