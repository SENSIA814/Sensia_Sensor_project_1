"""Bounded, timestamp-based continuity statistics, independent of ROS and Qt."""
class Continuity:
    def __init__(self, timeout, expected_hz=0):
        self.timeout=timeout;self.expected_hz=expected_hz
        self.count=0;self.first=None;self.last=None;self.last_stamp=None
        self.max_gap=0.;self.max_stamp_gap=0.;self.stalls=0;self.stalled=False
        self.stamp_backwards=0;self.stamp_repeated=0;self.large_stamp_gaps=0
        self.estimated_missing=0;self.events=[]

    def event(self,kind,**values):
        if len(self.events)<30:self.events.append(dict(kind=kind,**values))

    def check(self,now):
        if self.last is not None and now-self.last>self.timeout and not self.stalled:
            self.stalled=True;self.stalls+=1
            self.event('arrival_stall',at=now,gap=now-self.last)

    def observe(self,now,stamp=None):
        if self.last is not None:
            self.max_gap=max(self.max_gap,now-self.last)
            self.check(now)
        if stamp is not None and self.last_stamp is not None:
            gap=stamp-self.last_stamp
            self.max_stamp_gap=max(self.max_stamp_gap,gap)
            if gap<0:self.stamp_backwards+=1;self.event('stamp_backwards',at=now,delta=gap)
            elif gap==0:self.stamp_repeated+=1
            elif self.expected_hz and gap>1.5/self.expected_hz:
                self.large_stamp_gaps+=1
                self.estimated_missing+=max(1,round(gap*self.expected_hz)-1)
        if self.first is None:self.first=now
        self.last=now;self.last_stamp=stamp;self.count+=1;self.stalled=False

    def snapshot(self,now):
        self.check(now)
        return dict(count=self.count,hz=(self.count-1)/(self.last-self.first) if self.count>1 else 0.,
                    age_s=None if self.last is None else now-self.last,
                    max_arrival_gap_s=max(self.max_gap,now-self.last) if self.last is not None else None,
                    max_source_gap_s=self.max_stamp_gap,arrival_stalls=self.stalls,
                    timeout_s=self.timeout,stamp_backwards=self.stamp_backwards,
                    stamp_repeated=self.stamp_repeated,source_gap_events=self.large_stamp_gaps,
                    estimated_missing_samples=self.estimated_missing,events=self.events)
