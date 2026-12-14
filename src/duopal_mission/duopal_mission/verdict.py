"""Pass or fail of a mission, criterion by criterion, on ground truth."""

# Defaults of the limits; the supervisor takes them as parameters.
LIMITS = {'max_slot_error_cm': 3.0, 'max_slot_error_deg': 3.0,
          'max_placement_error_cm': 3.0, 'max_placement_error_deg': 3.0,
          'max_f_int': 15.0, 'max_tilt_deg': 5.0, 'min_clearance': 0.6}


def pose_criterion(true, perceived, max_cm, max_deg):
    """Errors are {'position_cm', 'yaw_deg'}; true is None if it was not measured."""
    out = {'value': true, 'limit': {'position_cm': max_cm, 'yaw_deg': max_deg},
           'pass': None if true is None else
           true['position_cm'] <= max_cm and abs(true['yaw_deg']) <= max_deg}
    out['perceived'] = perceived
    return out


def bound(value, limit, passes):
    return {'value': value, 'limit': limit, 'pass': None if value is None else passes(value, limit)}


def judge(final_state, slot_errors, placement, peak_f_int, peak_tilt_deg, clearance,
          limits=LIMITS):
    """slot_errors: per robot (true, perceived); placement: (true, perceived).

    A criterion that could not be measured has pass None; success needs every pass to be True.
    """
    criteria = {'final_state': {'value': final_state, 'limit': 'DONE',
                                'pass': final_state == 'DONE'}}
    for ns, (true, perceived) in slot_errors.items():
        criteria[f'slot_error_{ns}'] = pose_criterion(
            true, perceived, limits['max_slot_error_cm'], limits['max_slot_error_deg'])
    criteria['placement'] = pose_criterion(
        *placement, limits['max_placement_error_cm'], limits['max_placement_error_deg'])
    criteria['peak_f_int_N'] = bound(peak_f_int, limits['max_f_int'], lambda v, m: v < m)
    criteria['peak_tilt_deg'] = bound(peak_tilt_deg, limits['max_tilt_deg'], lambda v, m: v < m)
    criteria['min_robot_clearance_m'] = bound(clearance, limits['min_clearance'],
                                              lambda v, m: v >= m)
    return {'success': all(c['pass'] is True for c in criteria.values()),
            'failed': [n for n, c in criteria.items() if c['pass'] is False],
            'not_evaluated': [n for n, c in criteria.items() if c['pass'] is None],
            'criteria': criteria}
