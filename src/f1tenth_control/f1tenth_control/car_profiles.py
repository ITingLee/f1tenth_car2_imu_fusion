"""Per-car settings: no automatic wheel-sign detection or mounting calibration."""
PROFILES = {
    'car1': {'domain': 51, 'wheel_vx_sign': 1.0},
    'car2': {'domain': 52, 'wheel_vx_sign': -1.0},
}


def get_profile(name):
    if name not in PROFILES:
        raise ValueError('car must be car1 or car2')
    return dict(PROFILES[name])
