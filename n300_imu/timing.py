"""Sensor-clock diagnostics; host arrival times never become integration dt."""

class LinkTiming:
    def __init__(self, period_ms=2):
        self.period_ms = period_ms
        self.last_stamp = None
        self.unwrapped_ms = 0
        self.offset_min_ns = None
        self.missing = self.duplicates = self.resets = self.irregular = 0
        self.maximum_lag_ms = 0.

    def observe(self, stamp, receive_ns):
        if self.last_stamp is not None:
            delta = (stamp-self.last_stamp)&0xffffffff
            if delta == 0:
                self.duplicates += 1
            elif delta > 100:
                self.resets += 1
                self.offset_min_ns = None
            else:
                self.unwrapped_ms += delta
                if delta % self.period_ms:
                    self.irregular += 1
                self.missing += max(0, delta//self.period_ms-1)
        self.last_stamp = stamp
        offset = receive_ns-self.unwrapped_ms*1_000_000
        self.offset_min_ns = offset if self.offset_min_ns is None else min(self.offset_min_ns, offset)
        lag = (offset-self.offset_min_ns)/1_000_000
        self.maximum_lag_ms = max(self.maximum_lag_ms, lag)
        return dict(missing_samples=self.missing, clock_duplicates=self.duplicates,
                    clock_resets=self.resets, irregular_intervals=self.irregular,
                    receive_lag_relative_ms=lag, receive_lag_max_ms=self.maximum_lag_ms)
