"""Identify the five expected camera roles using the board's current registry."""
from realsense_multi.config import load_registry, service_unit
from oak_camera import CHASSIS_ALIAS
from .control import SERVICES

CAMERA_ALIASES = ('head_d457', 'chest_d430', CHASSIS_ALIAS, 'left_wrist_rgb', 'right_wrist_rgb')


def installed_cameras():
    by_alias = {camera['alias']: camera for camera in load_registry()}
    aliases = list(CAMERA_ALIASES)
    if CHASSIS_ALIAS not in by_alias and 'chassis_d457' in by_alias:
        aliases[aliases.index(CHASSIS_ALIAS)] = 'chassis_d457'
    missing = set(aliases) - set(by_alias)
    if missing:
        raise ValueError('Missing camera registrations: ' + ', '.join(sorted(missing)))
    return [by_alias[alias] for alias in aliases]


def capture_units():
    return [service_unit(camera) for camera in installed_cameras()] + list(SERVICES.values())
