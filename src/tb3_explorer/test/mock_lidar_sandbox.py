"""Sandbox mock LiDAR untuk mencoba sector_min tanpa ROS / Gazebo.

Jalankan:
    python3 src/tb3_explorer/test/mock_lidar_sandbox.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tb3_explorer.lidar_perception import sector_min  # noqa: E402

INF = math.inf
INC = math.radians(1)  # 360 sinar, resolusi 1 derajat (seperti TurtleBot3 LDS)


def make_scan(obstacles=None, noise=None):
    """Buat array 360 sinar LiDAR buatan.

    obstacles: dict {derajat_0_sd_359: jarak_meter}
    noise: dict {derajat: nilai_noise (misal 0.05, 0.0, nan, inf)}
    """
    ranges = [INF] * 360
    for deg, dist in (obstacles or {}).items():
        ranges[deg % 360] = dist
    for deg, val in (noise or {}).items():
        ranges[deg % 360] = val
    return ranges


def inspect_scan(title, ranges):
    front = sector_min(ranges, 0.0, INC, -30, 30, range_max=3.5, range_min=0.12)
    left = sector_min(ranges, 0.0, INC, 30, 100, range_max=3.5, range_min=0.12)
    right = sector_min(ranges, 0.0, INC, -100, -30, range_max=3.5, range_min=0.12)
    rear = sector_min(ranges, 0.0, INC, 150, -150, range_max=3.5, range_min=0.12)
    print(f'=== {title} ===')
    print(f'  front (-30..30)   : {front:.2f} m')
    print(f'  left  (30..100)   : {left:.2f} m')
    print(f'  right (-100..-30) : {right:.2f} m')
    print(f'  rear  (150..-150) : {rear:.2f} m\n')


def main():
    # Skenario 1: Jalan lega + ada noise < range_min (0.05 m) dan NaN di depan
    s1 = make_scan(
        obstacles={15: 1.25},
        noise={0: 0.05, 5: float('nan'), 355: 0.0},
    )
    inspect_scan('Skenario 1: Filter noise < range_min & NaN di depan', s1)

    # Skenario 2: Dinding kanan dekat (0.42 m) & objek di belakang (-165 deg = 195 deg)
    s2 = make_scan(
        obstacles={270: 0.42, 195: 0.30, 180: 0.55},
    )
    inspect_scan('Skenario 2: Dinding kanan + objek belakang (wrap-around +-180)', s2)

    # Skenario 3: Lorong sempit (kiri & kanan dekat, depan lega)
    s3 = make_scan(
        obstacles={85: 0.32, 275: 0.38},
    )
    inspect_scan('Skenario 3: Lorong sempit (kiri=0.32 m, kanan=0.38 m)', s3)


if __name__ == '__main__':
    main()
