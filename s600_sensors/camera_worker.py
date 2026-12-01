"""Private local child process: isolate camera deserialization from IMU's GIL."""
import argparse
import json
from multiprocessing.connection import Connection
import os
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fd", type=int, required=True)
    parser.add_argument("--camera", required=True)
    parser.add_argument("--streams", required=True)
    args = parser.parse_args()
    pipe = Connection(args.fd)
    node = None
    import rclpy
    try:
        from realsense_multi.client import CameraClient
        rclpy.init()
        node = CameraClient(args.camera, streams=json.loads(args.streams))
        pipe.send(dict(ok=True, name=node.get_name(), camera=node.camera, pid=os.getpid()))
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.005)
            if not pipe.poll():
                continue
            request = pipe.recv()
            operation = request["op"]
            if operation == "quit":
                pipe.send(dict(ok=True))
                break
            if operation == "status":
                pipe.send(dict(ok=True, sequences=dict(node.sequences), keys=list(node.latest), received=dict(node.received)))
            elif operation == "get":
                key = request["key"]
                if key not in node.latest:
                    pipe.send(dict(ok=False, missing=key, error="No message yet: "+key))
                else:
                    pipe.send(dict(ok=True, message=node.latest[key], sequence=node.sequences[key]))
            else:
                pipe.send(dict(ok=False, error="Unsupported local operation"))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            pipe.send(dict(ok=False, error=str(exc)))
        except (OSError, EOFError):
            pass
    finally:
        pipe.close()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
