"""Validated, session-scoped settings shared by both Metal arms."""

import json
import math
import os
import re
import tempfile
from pathlib import Path


DEFAULT_NAME = 'Station default'
PROFILE_PATH = Path.home() / '.config' / 'metal-station' / 'motion-profiles.json'
KEY_PATH = PROFILE_PATH.with_name('profile-key')
PROFILE_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,39}')

# (label, default, minimum, maximum, editor step)
FIELDS = {
    'broad_deg_s': ('Broad moves (°/s)', 7.0, .5, 7.0, .1),
    'fold_deg_s': ('Fold and unfold (°/s)', 3.5, .5, 3.5, .1),
    'loaded_deg_s': ('Loaded lift and setdown (°/s)', 1.5, .5, 1.5, .1),
    'feedforward_scale': ('SDK feedforward scale', 1.0, .5, 1.0, .01),
    'gripper_rated_a': ('Timed threshold (gripper reference A)', 2.5, .25, 2.5, .05),
    'gripper_instant_a': ('Instant trip (gripper reference A)', 5.0, .5, 5.0, .05),
    'gripper_max_temp_c': ('Gripper temperature limit (°C)', 50.0, 40.0, 70.0, 1.0),
    'gripper_slowdown_factor': ('Grip current slowdown (0–1)', .8, 0., 1., .05),
    'gripper_step_settle_s': ('Grip step settle time (s)', 8., 2., 15., .5),
    'gripper_close_timeout_s': ('Gripper close timeout (s)', 90., 5., 180., 5.),
    'gripper_open_timeout_s': ('Gripper open timeout (s)', 90., 5., 180., 5.),
    'gripper_ambient_step_mm': ('Grip direct-move threshold (mm)', 2., 1., 3., 1.),
    'gripper_ambient_velocity_ratio': ('Grip free-air velocity (1–10)', 5., 1., 10., 1.),
    'joint_prelimit_fraction': ('Joint prelimit fraction', .8, .5, .95, .05),
}
DEFAULTS = {name: field[1] for name, field in FIELDS.items()}


def validate_settings(values):
    # Existing saved profiles predate the slowdown field. Supply its default
    # until an operator next saves that profile through the station dashboard.
    optional = {'gripper_max_temp_c', 'gripper_slowdown_factor', 'gripper_step_settle_s',
                'gripper_close_timeout_s', 'gripper_open_timeout_s',
                'gripper_ambient_step_mm', 'gripper_ambient_velocity_ratio',
                'joint_prelimit_fraction'}
    if (not isinstance(values, dict) or not set(FIELDS) - optional <= values.keys()
            or not values.keys() <= FIELDS.keys()):
        raise ValueError('Supply every profile setting')
    values = {**DEFAULTS, **values}
    for name, (label, _, minimum, maximum, _) in FIELDS.items():
        value = values[name]
        if (type(value) not in (int, float) or not minimum <= value <= maximum
                or not math.isfinite(value)):
            raise ValueError(f'{label} must be between {minimum:g} and {maximum:g}')
    if values['gripper_instant_a'] <= values['gripper_rated_a']:
        raise ValueError('Instant gripper trip must exceed the timed threshold')
    if int(values['gripper_ambient_velocity_ratio']) != values['gripper_ambient_velocity_ratio']:
        raise ValueError('Grip free-air velocity must be a whole-number SDK ratio')
    return {key: float(values[key]) for key in FIELDS}


def read_profiles(path=None):
    path = PROFILE_PATH if path is None else path
    try:
        state = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {'active': DEFAULT_NAME, 'profiles': {DEFAULT_NAME: DEFAULTS.copy()}}
    if not isinstance(state, dict) or not isinstance(state.get('profiles'), dict):
        raise ValueError('Invalid saved profiles')
    profiles = {DEFAULT_NAME: DEFAULTS.copy()}
    for name, values in state['profiles'].items():
        if name == DEFAULT_NAME or not PROFILE_NAME.fullmatch(name):
            raise ValueError('Invalid saved profile name')
        profiles[name] = validate_settings(values)
    active = state.get('active')
    if not isinstance(active, str) or active not in profiles:
        raise ValueError('Active profile is missing')
    return {'active': active, 'profiles': profiles}


def update_profiles(change, path=None):
    path = PROFILE_PATH if path is None else path
    state = read_profiles(path)
    if not isinstance(change, dict) or not isinstance(change.get('name'), str):
        raise ValueError('Provide a profile name')
    name = change['name'].strip()
    if not PROFILE_NAME.fullmatch(name):
        raise ValueError('Use 1–40 letters, numbers, spaces, underscores or hyphens')
    action = change.get('action')
    if action == 'save':
        if name == DEFAULT_NAME:
            raise ValueError('Choose a new name for a copy of the station default')
        if name not in state['profiles'] and len(state['profiles']) >= 41:
            raise ValueError('The station can store up to 40 custom profiles')
        state['profiles'][name] = validate_settings(change.get('settings'))
    elif action == 'activate':
        if name not in state['profiles']:
            raise ValueError('Save the profile before selecting it')
        state['active'] = name
    else:
        raise ValueError('Unknown profile action')
    custom = {key: value for key, value in state['profiles'].items() if key != DEFAULT_NAME}
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as output:
            json.dump({'active': state['active'], 'profiles': custom}, output, indent=2)
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)
    return state


def load_session_settings(gauntlet_7=False):
    state = read_profiles()
    name = state['active']
    settings = state['profiles'][name]
    if gauntlet_7:
        speed = DEFAULTS['broad_deg_s']
        name += ' · 7 deg/s gauntlet'
        settings = {**settings, 'broad_deg_s': speed, 'fold_deg_s': speed}
    os.environ['METAL_FEEDFORWARD_SCALE'] = str(settings['feedforward_scale'])
    return name, settings


def broad_speed_for(settings, mode):
    return settings['broad_deg_s'] / (2 if mode == 1 else 1)
