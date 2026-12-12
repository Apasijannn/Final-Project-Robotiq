"""Sandbox mock LiDAR & robot virtual untuk mencoba extract_sectors + apply_safety.

Jalankan:
    python3 src/tb3_explorer/test/mock_lidar_sandbox.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from tb3_explorer.lidar_perception import apply_safety, extract_sectors  # noqa: E402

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


def run_scenario(title, ranges, cmd_linear, cmd_angular):
    sec = extract_sectors(ranges, 0.0, INC, range_max=3.5, range_min=0.12)
    safe_lin, safe_ang = apply_safety(cmd_linear, cmd_angular, sec)
    print(f'=== {title} ===')
    print(f'  sektor     : front={sec.front:.2f} left={sec.left:.2f} '
          f'right={sec.right:.2f} rear={sec.rear:.2f}')
    print(f'  cmd awal   : linear={cmd_linear:+.2f} m/s, angular={cmd_angular:+.2f} rad/s')
    print(f'  cmd safety : linear={safe_lin:+.2f} m/s, angular={safe_ang:+.2f} rad/s\n')


def main():
    # Skenario 1: Jalan lega + noise < range_min (0.05 m) & NaN di depan
    s1 = make_scan(
        obstacles={15: 1.25},
        noise={0: 0.05, 5: float('nan'), 355: 0.0},
    )
    run_scenario('Skenario 1: Filter noise < range_min & NaN', s1, 0.22, 0.0)

    # Skenario 2: Robot coba mundur (RECOVERY), tapi ada objek belakang 0.30 m
    s2 = make_scan(obstacles={270: 0.42, 195: 0.30, 180: 0.55})
    run_scenario('Skenario 2: Mundur ditahan karena belakang mepet (0.30 m)', s2, -0.11, 0.0)

    # Skenario 3: Lorong sempit, coba belok kiri saat kiri 0.28 m (< 0.35 m)
    s3 = make_scan(obstacles={85: 0.28, 275: 0.60})
    run_scenario('Skenario 3: Belok kiri ditahan karena kiri mepet (0.28 m)', s3, 0.22, 0.50)

    # Skenario 4: Kanan mepet (0.25 m), coba belok kanan -> ditahan
    s4 = make_scan(obstacles={90: 0.90, 270: 0.25})
    run_scenario('Skenario 4: Belok kanan ditahan karena kanan mepet (0.25 m)', s4, 0.22, -0.50)


if __name__ == '__main__':
    main()
