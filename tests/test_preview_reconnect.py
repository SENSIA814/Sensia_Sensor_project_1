import threading
import time
from d457_camera.reconnect import PreviewConnection


class FastEvent:
    def __init__(self):
        self.stopped = False
        self.delays = []
    def is_set(self): return self.stopped
    def set(self): self.stopped = True
    def wait(self, delay):
        self.delays.append(delay)
        return self.stopped


def test_reconnect_closes_old_transport_resumes_packets_and_never_replays_controls():
    stop = FastEvent()
    transports = []
    received = []

    class Transport:
        def __init__(self):
            self.eof = False; self.error = ''; self.bytes = 0
            self.sent = []; self.closed = False; self.polls = 0
            transports.append(self)
        def connect(self): pass
        def send(self, cmd):
            self.sent.append(cmd)
            if cmd['op'] == 'configure':
                raise BrokenPipeError('outcome unknown')
        def poll(self, timeout):
            self.polls += 1; self.bytes += 50
            return [({'connection': len(transports)}, b'')]
        def close(self): self.closed = True

    loop = PreviewConnection(Transport, stop)
    loop.set_preview({'op': 'preview', 'mode': 'all'})
    assert not loop.submit({'op':'configure'})
    def receive(header, payload):
        received.append(header['connection'])
        if len(transports) == 1:
            # First callback precedes online transition, the next one can queue.
            if transports[0].polls == 2:
                assert loop.submit({'op':'configure'})
        else:
            stop.set()
    loop.run(receive)
    assert received[-1] == 2 and loop.reconnects == 1
    assert all(t.closed for t in transports)
    assert transports[1].sent == [{'op':'preview','mode':'all'}]
    assert not loop.error and not loop.online and loop.bytes >= 100
    assert not loop.submit({'op':'configure'})


def test_eof_backoff_is_bounded_and_stop_interrupts_wait():
    stop = FastEvent(); attempts = []
    class Transport:
        bytes = 0; eof = True; error = 'closed'
        def connect(self): attempts.append(self)
        def poll(self, timeout):
            if len(attempts) == 6: stop.set()
            return []
        def close(self): pass
    loop = PreviewConnection(Transport, stop)
    loop.run(lambda *_: None)
    assert stop.delays == [1,2,4,8,8,8]
    assert loop.reconnects == 5


def test_stale_connection_rejects_control_commands():
    loop = PreviewConnection(lambda: None, threading.Event())
    loop.online = True; loop.last_packet = time.monotonic()-4
    assert not loop.submit({'op':'recalibrate'})
    loop.last_packet = time.monotonic()
    assert loop.submit({'op':'recalibrate'})


def test_sensor_reconnect_resets_backlog_clock_and_pending_payload():
    from s600_sensors.panel import Worker
    worker = Worker('test','user')
    worker.receive({'board_monotonic':time.monotonic()-100,'cloud':{'count':1}}, b'old')
    worker.new_connection()
    assert worker.take() is None and worker.min_offset is None
    worker.receive({'board_monotonic':time.monotonic()+200}, b'')
    header, payload, _ = worker.take()
    assert header['relative_backlog_s'] == 0 and not payload


def test_camera_mode_updates_during_disconnection_survive_next_connection():
    from d457_camera.app import Worker
    worker = Worker({'preview_mode':'summary'})
    assert worker.send({'op':'preview','mode':'images'})
    assert worker.config['preview_mode'] == 'images'
    assert worker.connection.preview_command['mode'] == 'images'
    assert not worker.send({'op':'parameters','values':{'fps':30}})
