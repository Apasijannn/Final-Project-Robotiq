"""Unit test untuk patrol_utils.py (Pemilik: #9 Integration QA, Benchmark & Docs).

Jalankan: python3 test/test_patrol_utils.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tb3_explorer.patrol_utils import (  # noqa: E402
    parse_waypoints, validate_mission_params, yaw_to_quaternion_zw)


def test_yaw_to_quaternion_zw():
    qz, qw = yaw_to_quaternion_zw(0.0)
    assert math.isclose(qz, 0.0, abs_tol=1e-9) and math.isclose(qw, 1.0, abs_tol=1e-9)
    qz, qw = yaw_to_quaternion_zw(math.pi)
    assert math.isclose(qz, 1.0, abs_tol=1e-9) and math.isclose(qw, 0.0, abs_tol=1e-9)


def test_parse_waypoints_pads_missing_names():
    route = parse_waypoints([1.0, 2.0, 0.0, 3.0, 4.0, 1.57], ['A'])
    assert route == [('A', (1.0, 2.0, 0.0)), ('WP2', (3.0, 4.0, 1.57))]


def test_parse_waypoints_rejects_invalid_length():
    for bad in ([], [1.0, 2.0]):
        try:
            parse_waypoints(bad, [])
            assert False, f'seharusnya ValueError untuk {bad}'
        except ValueError:
            pass


def test_validate_mission_params():
    pose, loops, timeout = validate_mission_params([0, 0, 0], 2, 60.0)
    assert pose == (0.0, 0.0, 0.0) and loops == 2 and timeout == 60.0
    try:
        validate_mission_params([0, 0], 1, 10.0)
        assert False
    except ValueError:
        pass
    try:
        validate_mission_params([0, 0, 0], 0, 10.0)
        assert False
    except ValueError:
        pass


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
    print('OK (test_patrol_utils)')
