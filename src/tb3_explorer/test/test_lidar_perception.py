"""Unit test untuk lidar_perception.py (Pemilik: #3 LiDAR Perception & Safety).

Jalankan: python3 test/test_lidar_perception.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tb3_explorer.lidar_perception import (  # noqa: E402
    Sectors, apply_safety, extract_sectors, sector_min)

INF = math.inf


def test_sector_min_filters_range_min_and_nan():
    ranges = [INF] * 360
    ranges[0] = 0.05          # di bawah range_min=0.12 -> harus dibuang
    ranges[5] = float('nan')  # NaN -> dibuang
    ranges[15] = 0.8          # valid
    inc = math.radians(1)
    assert sector_min(ranges, 0.0, inc, -30, 30, range_max=3.5, range_min=0.12) == 0.8


def test_sector_min_rear_wraparound():
    ranges = [INF] * 360
    ranges[180] = 0.45  # tepat di belakang (180 / -180 derajat)
    ranges[165] = 0.90  # kiri-belakang
    ranges[195] = 0.30  # kanan-belakang (-165 derajat)
    inc = math.radians(1)
    assert sector_min(ranges, 0.0, inc, 150, -150, range_max=3.5, range_min=0.12) == 0.30


def test_extract_sectors_returns_all_four():
    ranges = [INF] * 360
    ranges[0] = 1.0     # front
    ranges[90] = 0.6    # left
    ranges[270] = 0.5   # right
    ranges[180] = 0.4   # rear
    inc = math.radians(1)
    sec = extract_sectors(ranges, 0.0, inc, range_max=3.5, range_min=0.12)
    assert sec == Sectors(front=1.0, left=0.6, right=0.5, rear=0.4)


def test_apply_safety_blocks_unsafe_reverse_and_side_turn():
    # Belakang terlalu dekat -> hentikan mundur
    lin, ang = apply_safety(-0.11, 0.0, Sectors(rear=0.25))
    assert lin == 0.0 and ang == 0.0

    # Kiri terlalu dekat saat maju & belok kiri -> tahan belok kiri
    lin, ang = apply_safety(0.22, 0.5, Sectors(left=0.25, right=1.0))
    assert lin == 0.22 and ang == 0.0

    # Kanan terlalu dekat saat maju & belok kanan -> tahan belok kanan
    lin, ang = apply_safety(0.22, -0.5, Sectors(left=1.0, right=0.25))
    assert lin == 0.22 and ang == 0.0


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
    print('OK (test_lidar_perception)')
