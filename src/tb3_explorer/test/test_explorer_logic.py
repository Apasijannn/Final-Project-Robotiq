"""Uji logika explorer tanpa ROS (Pemilik: #4 Exploration State Machine).

Jalankan: python3 test/test_explorer_logic.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tb3_explorer.explorer_logic import (  # noqa: E402
    FORWARD, RECOVERY, TURN, WALL_FOLLOW, Memory, Params, sector_min, step)

INF = math.inf
P = Params()


def test_sector_min_filters_noise_and_wraps():
    # 360 sinar, 1 derajat, mulai dari 0 (seperti TurtleBot3).
    ranges = [INF] * 360
    ranges[10] = 0.0          # noise, harus dibuang
    ranges[20] = 1.2          # kiri-depan
    ranges[350] = 0.7         # kanan-depan (-10 derajat)
    ranges[270] = 0.4         # kanan (-90 derajat)
    inc = math.radians(1)
    assert sector_min(ranges, 0.0, inc, -30, 30) == 0.7
    assert sector_min(ranges, 0.0, inc, -100, -30) == 0.4
    assert sector_min(ranges, 0.0, inc, 100, 170) == INF


def test_forward_when_clear():
    mem = Memory()
    assert step(mem, 0.0, INF, INF, INF, P) == (P.forward_speed, 0.0)
    assert mem.state == FORWARD


def test_turn_toward_open_side():
    mem = Memory()
    lin, ang = step(mem, 0.0, 0.3, 2.0, 0.5, P)
    assert mem.state == TURN and lin == 0.0 and ang > 0  # kiri lebih lega -> belok kiri
    mem = Memory()
    _, ang = step(mem, 0.0, 0.3, 0.5, 2.0, P)
    assert ang < 0


def test_turn_until_clear_then_forward():
    mem = Memory()
    step(mem, 0.0, 0.3, 2.0, 2.0, P)
    step(mem, 1.0, 0.6, 2.0, 2.0, P)            # masih < 1.5*safe -> tetap TURN
    assert mem.state == TURN
    step(mem, 2.0, 2.0, 2.0, 2.0, P)
    assert mem.state == FORWARD


def test_stuck_triggers_recovery_then_flips_turn_dir():
    mem = Memory()
    step(mem, 0.0, 0.3, 0.3, 0.3, P)
    first_dir = mem.turn_dir
    lin, _ = step(mem, P.turn_timeout + 0.1, 0.3, 0.3, 0.3, P)
    assert mem.state == RECOVERY and lin < 0 and mem.recoveries == 1
    step(mem, P.turn_timeout + 0.1 + P.recovery_time + 0.1, 0.3, 0.3, 0.3, P)
    assert mem.state == TURN and mem.turn_dir == -first_dir


def test_recovery_stops_early_if_rear_blocked():
    mem = Memory(state=RECOVERY, since=0.0, turn_dir=1.0)
    lin, ang = step(mem, 0.2, 0.3, 0.3, 0.3, P, rear=0.2)
    assert mem.state == TURN and lin == 0.0 and ang < 0


def test_wall_follow_p_control():
    mem = Memory()
    lin, ang = step(mem, 0.0, INF, INF, 0.3, P)   # terlalu dekat kanan -> belok kiri
    assert mem.state == WALL_FOLLOW and ang > 0 and 0.0 < lin <= P.forward_speed
    _, ang = step(mem, 0.1, INF, INF, 0.8, P)     # terlalu jauh -> belok kanan
    assert ang < 0
    _, ang = step(mem, 0.2, INF, INF, 0.0001, Params(kp=10.0))
    assert ang == P.turn_speed                  # dibatasi turn_speed


def test_damping_steers_back_before_error_grows():
    mem = Memory()
    for i in range(6):                            # masih terlalu dekat, tapi cepat menjauh
        _, ang = step(mem, i * 0.1, INF, INF, 0.30 + 0.015 * i, P)
    assert mem.state == WALL_FOLLOW and ang < 0   # sudah diluruskan sebelum lewat jarak ideal


def test_wall_lost_turns_right_into_door():
    mem = Memory()
    step(mem, 0.0, INF, INF, P.wall_distance, P)
    lin, ang = step(mem, 0.1, INF, INF, INF, P)  # dinding kanan habis = pintu
    assert mem.state == WALL_FOLLOW and lin > 0 and ang < 0


def test_following_wall_turns_left_at_corner():
    mem = Memory()
    step(mem, 0.0, INF, INF, P.wall_distance, P)
    _, ang = step(mem, 0.1, 0.3, 0.5, 2.0, P)    # kanan lebih lega, tetap putar kiri
    assert mem.state == TURN and ang > 0


def test_leaves_island_after_circling():
    mem = Memory()
    step(mem, 0.0, INF, INF, P.wall_distance, P)
    for i in range(1, 400):
        step(mem, i * 0.1, INF, INF, INF, P)     # mengitari terus ke kanan
    assert mem.state == FORWARD
    assert step(mem, 40.0, INF, INF, P.wall_distance, P) == (P.forward_speed, 0.0)


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
    print('OK (test_explorer_logic)')
