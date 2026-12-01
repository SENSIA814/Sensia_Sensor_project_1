"""Bound preview bandwidth and respond to backpressure without slowing capture."""
class PreviewBudget:
    def __init__(self,requested,bytes_per_second=1024*1024):
        self.requested=float(requested);self.bytes_per_second=bytes_per_second
        self.rate=float(requested);self.size=0.;self.reductions=0

    def observe(self,size,write_seconds=0.,backlogged=False):
        self.size=float(size) if not self.size else .8*self.size+.2*size
        target=min(self.requested,self.bytes_per_second/max(1.,self.size))
        if write_seconds>.3:target=min(target,1/max(write_seconds,1e-3))
        if backlogged:target=min(target,self.rate*.7)
        target=max(1.,target)
        if target<self.rate:self.rate=target;self.reductions+=1
        else:self.rate=min(target,self.rate+.05)
        return self.rate
