"""Station and slot geometry of a world configuration (poses are x, y, yaw)."""
import math

import numpy as np

PRE_SLOT = 0.5


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def slot_pose(config, station, ns):
    return compose(config['stations'][station], config['slots'][ns])


def pre_slot_pose(config, station, ns):
    return compose(slot_pose(config, station, ns), (-PRE_SLOT, 0.0, 0.0))


def panel_in_slot(config, ns):
    """Position of the panel centre in the base frame of a robot standing in its slot."""
    x, y, yaw = config['slots'][ns]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([-c * x - s * y, s * x - c * y])
