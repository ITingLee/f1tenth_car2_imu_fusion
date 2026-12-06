"""Profile defaults must not transfer Car 2's sign correction to Car 1."""
import runpy
from pathlib import Path

PROFILES = runpy.run_path(str(Path(__file__).resolve().parents[1]/'f1tenth_control/car_profiles.py'))


def test_profiles_are_separate():
    assert PROFILES['get_profile']('car1') == {'domain': 51, 'wheel_vx_sign': 1.0}
    assert PROFILES['get_profile']('car2') == {'domain': 52, 'wheel_vx_sign': -1.0}


def test_callers_cannot_mutate_defaults():
    p = PROFILES['get_profile']('car1')
    p['wheel_vx_sign'] = -1.
    assert PROFILES['get_profile']('car1')['wheel_vx_sign'] == 1.


def test_unknown_car_rejected():
    try:
        PROFILES['get_profile']('guess')
    except ValueError:
        return
    raise AssertionError('Unknown car must not silently select a profile')
