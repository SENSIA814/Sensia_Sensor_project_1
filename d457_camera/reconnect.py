"""Reconnect preview readers without restarting acquisition or replaying controls."""
from collections import deque
import threading
import time


class PreviewConnection:
    def __init__(self, factory, stop_event, on_error=lambda _: None, on_connect=lambda: None):
        self.factory, self.stop_event = factory, stop_event
        self.on_error, self.on_connect = on_error, on_connect
        self.lock = threading.Lock()
        self.commands = deque(maxlen=16)
        self.online = False
        self.last_packet = 0.
        self.bytes = 0
        self.error = ''
        self.reconnects = 0
        self.discarded_commands = 0
        self.preview_command = None

    def set_preview(self, command):
        if command.get('op') != 'preview':
            raise ValueError('Only preview selection may survive reconnect')
        with self.lock:
            self.preview_command = dict(command)

    def submit(self, command):
        with self.lock:
            if not self.online or time.monotonic()-self.last_packet >= 3 or len(self.commands) == self.commands.maxlen:
                return False
            self.commands.append(dict(command))
            return True

    def run(self, receive):
        delay = 1.
        attempts = 0
        while not self.stop_event.is_set():
            transport = None
            started = time.monotonic()
            byte_base = self.bytes
            try:
                if attempts:
                    self.reconnects += 1
                attempts += 1
                transport = self.factory()
                transport.connect()
                self.on_connect()
                sent_preview = None
                while not self.stop_event.is_set():
                    with self.lock:
                        commands = list(self.commands)
                        self.commands.clear()
                        preview = self.preview_command
                    if preview is not None and preview != sent_preview:
                        transport.send(preview)
                        sent_preview = preview
                    # These commands belong only to this connection. A failed
                    # send has an unknown outcome and must never be replayed.
                    for command in commands:
                        if self.stop_event.is_set():
                            break
                        transport.send(command)
                    for header, payload in transport.poll(.05):
                        receive(header, payload)
                        with self.lock:
                            self.last_packet = time.monotonic()
                            self.online = True
                            self.error = ''
                    self.bytes = byte_base+transport.bytes
                    if transport.eof:
                        raise ConnectionError(transport.error or 'S600 connection closed')
                    if time.monotonic()-max(started, self.last_packet) > 15:
                        raise TimeoutError('S600 preview silent for 15 seconds')
            except Exception as exc:
                if not self.stop_event.is_set():
                    self.error = '预览连接中断，正在自动重连：'+str(exc)[-500:]
                    self.on_error(self.error)
            finally:
                with self.lock:
                    self.online = False
                    self.discarded_commands += len(self.commands)
                    self.commands.clear()
                if transport is not None:
                    try:
                        transport.close()
                    except Exception:
                        pass
            if time.monotonic()-started > 10:
                delay = 1.
            if self.stop_event.wait(delay):
                break
            delay = min(8., delay*2)
