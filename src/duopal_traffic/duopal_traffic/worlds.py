"""Per-world configuration files of duopal_bringup."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory


def world_name(world):
    return os.path.splitext(os.path.basename(world))[0]


def _load(filename):
    path = os.path.join(get_package_share_directory('duopal_bringup'), 'config', filename)
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return yaml.safe_load(f)


def world_config(world):
    """Geometry, spawn poses and mapping route; None for worlds without a configuration."""
    return _load(f'{world_name(world).replace("duopal_", "", 1)}.yaml')


def zones_config(world):
    return _load(f'zones_{world_name(world)}.yaml')
