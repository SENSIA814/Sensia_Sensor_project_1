"""Explicit, audited HI91 500 Hz configuration. Normal acquisition never writes commands."""

import argparse
import json
import os
from pathlib import Path
import re
import select
import termios
import time

from .protocol import Parser
from .stream import DEFAULT_DEVICE, SerialPort


def configure(device, initial_baud, output):
    port = SerialPort(device, initial_baud)
    audit = {"device": device, "initial_baud": initial_baud, "transactions": []}

    def collect(seconds):
        parser = Parser()
        data = bytearray()
        stamps = []
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if select.select([port.fd], [], [], min(.05, max(0, end-time.monotonic())))[0]:
                chunk = os.read(port.fd, 65536)
                data.extend(chunk)
                stamps.extend(s.device_time_ms for s in parser.feed(chunk))
        # Only extract long printable runs, never interpret binary as an ACK.
        lines = [s.decode("ascii") for s in re.findall(rb"[\x20-\x7e\r\n]{8,}", data)]
        deltas = [(b-a)&0xffffffff for a,b in zip(stamps, stamps[1:])]
        return dict(ascii=lines, frames=len(stamps), stats=parser.stats,
                    intervals_ms={str(d): deltas.count(d) for d in sorted(set(deltas))})

    def command(cmd):
        termios.tcflush(port.fd, termios.TCIFLUSH)
        os.write(port.fd, (cmd+"\r\n").encode("ascii"))
        termios.tcdrain(port.fd)
        response = collect(.5)
        response["command"] = cmd
        audit["transactions"].append(response)
        print(json.dumps(response, ensure_ascii=False), flush=True)
        return "\n".join(response["ascii"])

    try:
        command("LOG VERSION")
        before = command("LOG COMCONFIG")
        command("LOG USRCONFIG")
        if "MSG=HI91" not in before or f"BAUD={initial_baud}" not in before:
            raise RuntimeError("Device identity/configuration response missing; no settings changed")
        if initial_baud != 921600:
            command("SERIALCONFIG 921600")
            attrs = termios.tcgetattr(port.fd)
            attrs[4:6] = [termios.B921600]*2
            termios.tcsetattr(port.fd, termios.TCSANOW, attrs)
            if "BAUD=921600" not in command("LOG COMCONFIG"):
                raise RuntimeError("Baud switch unconfirmed; stop before output-rate change")
        command("LOG HI91 ONTIME 0.002")
        after = command("LOG COMCONFIG")
        if "BAUD=921600" not in after or "MSG=HI91, ONTIME=2\n" not in after.replace("\r", ""):
            raise RuntimeError("500 Hz configuration response missing; not saved")
        audit["verification"] = collect(5)
        v = audit["verification"]
        if v["frames"] < 2400 or set(v["intervals_ms"]) != {"2"} or v["stats"]["crc_errors"]:
            raise RuntimeError("500 Hz raw-stream verification failed; not saved")
        if "OK" not in command("SAVECONFIG"):
            raise RuntimeError("Save acknowledgement missing")
        command("LOG COMCONFIG")
        audit["saved"] = True
    finally:
        port.close()
        Path(output).write_text(json.dumps(audit, ensure_ascii=False, indent=2), encoding="utf-8")
    return audit


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", default=DEFAULT_DEVICE)
    p.add_argument("--initial-baud", type=int, default=115200)
    p.add_argument("--output", default="n300_500hz_config.json")
    a = p.parse_args()
    print(json.dumps(configure(a.device, a.initial_baud, a.output), ensure_ascii=False))


if __name__ == "__main__":
    main()
