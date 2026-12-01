"""Real subprocess/PTY pipeline: corrupted header, full-rate JSON, control ACK."""

import json
import os
import pty
import queue
import struct
import subprocess
import sys
import threading
import unittest

from tests.test_n300_imu import KNOWN, packet
from n300_imu.pipeline import Pipeline


class StreamTests(unittest.TestCase):
    def test_disconnected_serial_close_releases_descriptor(self):
        from n300_imu.stream import SerialPort
        master, slave = pty.openpty()
        port = None
        try:
            port = SerialPort(os.ttyname(slave), 921600)
            descriptor = port.fd
            os.close(master); master = None
            port.close()
            self.assertIsNone(port.fd)
            with self.assertRaises(OSError):
                os.fstat(descriptor)
            port.close()  # Cleanup is safe after an unplug, including repeated cleanup.
        finally:
            if port is not None: port.close()
            if master is not None: os.close(master)
            os.close(slave)

    def test_raw_stream_markers_and_missing_frame_diagnostics(self):
        master,slave=pty.openpty();events=[];messages=queue.Queue()
        env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
        # -S disables site-packages: the S600 acquisition agent must be stdlib-only.
        p=subprocess.Popen([sys.executable,'-S','-u','-m','n300_imu.raw_stream','--device',os.ttyname(slave),
                            '--baud','921600','--stdio-control'],stdin=subprocess.PIPE,
                           stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,env=env)
        def drain():
            pipeline=Pipeline()
            for line in p.stdout:
                e=pipeline.process(json.loads(line))
                if e is not None:events.append(e);messages.put(e)
        thread=threading.Thread(target=drain,daemon=True);thread.start()
        def until(predicate):
            for _ in range(5000):
                e=messages.get(timeout=8)
                if e['type']=='error':raise AssertionError(e)
                if predicate(e):return e
            self.fail('Expected event not observed')
        try:
            until(lambda e:e['type']=='hello')
            p.stdin.write(json.dumps(dict(op='marker',phase='pipeline_probe',message='test marker'))+'\n');p.stdin.flush()
            until(lambda e:e['type']=='marker' and e['phase']=='pipeline_probe')
            for i in range(1200):
                body=bytearray(KNOWN[6:]);struct.pack_into('<I',body,8,i*2)
                struct.pack_into('<6f',body,12,0,0,1,0,0,0)
                frame=packet(body)
                if i==700:frame=b'\0'*8+frame[8:]  # CRC cannot count a missing header.
                view=memoryview(frame)
                while view:view=view[os.write(master,view):]
            last=until(lambda e:e['type']=='sample' and e['device_time_ms']==2398)
            self.assertTrue(last['ready']);self.assertEqual(last['missing_samples'],1)
            self.assertEqual(set(last['algorithms']),{'eskf','ahrs','suh'})
            p.stdin.write('{"op":"quit"}\n');p.stdin.flush()
            end=until(lambda e:e['type']=='summary');p.wait(timeout=5);thread.join(timeout=2)
            self.assertEqual(end['stats']['frames'],1199)
            self.assertEqual(end['stats']['discarded_bytes'],82)
            self.assertEqual(end['stats']['crc_errors'],0)
            self.assertEqual(sum(e['type']=='sample' for e in events),1199)
            self.assertEqual(end['device_commands_sent'],0)
            self.assertEqual(end['algorithm_location'],'PC')
            self.assertGreaterEqual(end['reader_queue_peak_chunks'],1)
            self.assertEqual(p.returncode,0)
        finally:
            if p.poll() is None:p.terminate();p.wait(timeout=5)
            os.close(master);os.close(slave)
            for f in (p.stdin,p.stdout,p.stderr):f.close()


if __name__=='__main__':unittest.main()
