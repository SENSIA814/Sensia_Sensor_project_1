"""Record S600 data without opening the desktop visualization."""

import argparse
import json
import time

from .recording import Recorder
from .stream import DEFAULT_DEVICE, DEFAULT_BAUD
from .transport import Transport


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="192.168.1.135")
    p.add_argument("--user", default="sunrise")
    p.add_argument("--device", default=DEFAULT_DEVICE)
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    p.add_argument("--local", action="store_true")
    p.add_argument("--duration", type=float, default=30.)
    p.add_argument("--output", default="diagnostics/n300_imu/runs")
    args = p.parse_args()
    t = Transport(args.host,args.user,args.device,args.baud,args.local)
    rec = Recorder(args.output)
    started = time.monotonic(); sample = None; summary = None; error = None; quitting = False
    print("Recording:",rec.path,flush=True)
    try:
        t.connect()
        started = time.monotonic()
        while not t.eof:
            for event in t.poll():
                rec.write(event)
                if event["type"] == "sample": sample = event
                elif event["type"] == "summary": summary = event
                elif event["type"] == "error": error = event["message"]
            if args.duration and time.monotonic()-started >= args.duration and not quitting:
                t.send({"op":"quit"}); quitting=True; stop_at=time.monotonic()
            if quitting and time.monotonic()-stop_at>5:
                raise RuntimeError("Stop acknowledgement timed out")
        if error:
            raise RuntimeError(error)
        if not summary or sample is None:
            raise RuntimeError("采集异常结束："+t.stderr.decode(errors="replace"))
    except KeyboardInterrupt:
        pass
    finally:
        t.close(); rec.close()
    result = dict(recording=str(rec.path.resolve()), samples=rec.count, summary=summary,
                  last_sample=sample)
    (rec.path/"result.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({k:v for k,v in result.items() if k!="last_sample"},ensure_ascii=False,indent=2))


if __name__ == "__main__":
    main()
