from duopal_mission.verdict import judge

GOOD = {'position_cm': 0.8, 'yaw_deg': -0.4}
SLOTS = {'tiago_1': (GOOD, GOOD), 'tiago_2': (GOOD, GOOD)}


def test_success():
    out = judge('DONE', SLOTS, (GOOD, GOOD), 3.5, 0.1, 1.6)
    assert out['success'] and not out['failed'] and not out['not_evaluated']


def test_each_limit_fails_on_its_own():
    out = judge('DONE', SLOTS, ({'position_cm': 0.8, 'yaw_deg': -3.1}, GOOD), 15.0, 5.0, 0.59)
    assert not out['success']
    assert out['failed'] == ['placement', 'peak_f_int_N', 'peak_tilt_deg',
                             'min_robot_clearance_m']


def test_what_was_not_measured_is_no_success():
    out = judge('SAFE_STOP', {'tiago_1': (None, None)}, (None, None), None, None, None)
    assert not out['success'] and out['failed'] == ['final_state']
    assert len(out['not_evaluated']) == 5
