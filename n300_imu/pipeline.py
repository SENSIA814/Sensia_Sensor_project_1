"""PC-side common-clock filter pipeline, separate from serial acquisition."""

import time
from .protocol import Sample
from .eskf import Estimator, ESKF_REVISION
from .comparison import Comparison
from .timing import LinkTiming


class Pipeline:
    def __init__(self):
        self.estimator=Estimator();self.comparison=Comparison();self.arrival=LinkTiming()
        self.count=0;self.total_us=0.;self.max_us=0.

    def process(self,event):
        kind=event['type']
        if kind=='measurement':
            start=time.perf_counter_ns()
            arrival=self.arrival.observe(event['device_time_ms'],time.monotonic_ns())
            sample=Sample(**{key:event[key] for key in Sample.__dataclass_fields__})
            result=self.estimator.update(sample)
            if result is None:return None
            self.comparison.update(result,self.estimator.filter)
            for key in ('receive_monotonic_ns','source_queue_lag_ms','missing_samples','clock_duplicates',
                        'clock_resets','irregular_intervals','receive_lag_relative_ms','receive_lag_max_ms'):
                result[key]=event.get(key)
            result['pc_receive_lag_relative_ms']=arrival['receive_lag_relative_ms']
            elapsed=(time.perf_counter_ns()-start)/1000
            result.update(processing_us=elapsed,algorithm_location='PC')
            self.count+=1;self.total_us+=elapsed;self.max_us=max(self.max_us,elapsed)
            return result
        if kind=='recalibrate':
            self.estimator=Estimator();self.comparison=Comparison()
        elif kind=='hello':
            event.update(algorithm='ESKF / AHRS EKF / Suh-IKF',algorithm_location='PC',
                         eskf_revision=ESKF_REVISION)
        elif kind=='marker':
            event['elapsed_s']=self.estimator.elapsed
        elif kind=='summary':
            event.update(ready=self.estimator.ready,time_resets=self.estimator.resets,
                         eskf_revision=ESKF_REVISION,
                         algorithm_faults=self.comparison.faults,
                         processing_mean_us=self.total_us/max(1,self.count),processing_max_us=self.max_us,
                         pc_receive_lag_max_ms=self.arrival.maximum_lag_ms)
        return event
