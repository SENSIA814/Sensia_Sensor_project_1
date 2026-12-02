from s600_sensors.continuity import Continuity


def test_stall_is_counted_once_until_data_resumes():
    c=Continuity(.5,50);c.observe(1.,100.);c.check(2.);c.check(3.)
    c.observe(4.,100.04);c.observe(4.02,100.06)
    s=c.snapshot(4.03)
    assert s['arrival_stalls']==1 and s['max_arrival_gap_s']==3.
    assert s['estimated_missing_samples']==1 and s['count']==3


def test_source_discontinuity_is_separate_from_receive_jitter():
    c=Continuity(.5,100)
    c.observe(0.,10.);c.observe(.2,10.01);c.observe(.21,10.01);c.observe(.22,9.)
    s=c.snapshot(.23)
    assert s['arrival_stalls']==0 and s['stamp_repeated']==1 and s['stamp_backwards']==1
    assert s['estimated_missing_samples']==0


def test_trailing_silence_is_detected_without_another_frame():
    c=Continuity(.1);c.observe(1.)
    assert c.snapshot(1.2)['arrival_stalls']==1
    assert c.snapshot(2.)['arrival_stalls']==1


def test_oak_image_sequence_gaps_are_counted_during_stress():
    from s600_sensors.stress import quality_deltas

    def diagnostics(depth_gaps, frames):
        return {'chassis_oak_d_pro/diagnostics': [{'name': 'chassis_oak_d_pro: OAK capture', 'values': {
            'sequence_gaps': {'color': 1, 'depth': depth_gaps}, 'frames': {'color': frames, 'depth': frames}}}]}

    diff = quality_deltas(diagnostics(2, 40), diagnostics(3, 100))
    assert diff == {'chassis_oak_d_pro/diagnostics/chassis_oak_d_pro: OAK capture/sequence_gaps.color': 0,
                    'chassis_oak_d_pro/diagnostics/chassis_oak_d_pro: OAK capture/sequence_gaps.depth': 1}
