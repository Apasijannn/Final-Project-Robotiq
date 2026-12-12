"""Pemrosesan sensor LiDAR dan lapisan pengaman (Pemilik: #3 LiDAR Perception & Safety).

Modul murni tanpa dependensi ROS supaya bisa dikerjakan dan diuji secara paralel.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Sectors:
    """Jarak terdekat (meter) pada 4 sektor di sekitar robot. inf = lega."""
    front: float = math.inf
    left: float = math.inf
    right: float = math.inf
    rear: float = math.inf


def _in_sector(deg, start_deg, end_deg):
    """Cek apakah sudut deg dalam [-180, 180) berada di sektor [start_deg, end_deg].

    Mendukung sektor yang melewati batas +-180 derajat (misalnya sektor belakang 150..-150).
    """
    if start_deg <= end_deg:
        return start_deg <= deg <= end_deg
    return deg >= start_deg or deg <= end_deg


def sector_min(ranges, angle_min, angle_increment, start_deg, end_deg,
               range_max=math.inf, range_min=0.0):
    """Jarak terdekat yang valid di sektor [start_deg, end_deg] (0 = depan, + = kiri).

    Nilai <= range_min, >= range_max, inf, atau NaN dibuang (noise / di luar jangkauan).
    Kalau sektor kosong, kembalikan inf (artinya: lega).
    """
    best = math.inf
    low = max(0.0, float(range_min))
    for i, r in enumerate(ranges):
        if not (low < r < range_max):
            continue
        deg = math.degrees(angle_min + i * angle_increment)
        deg = (deg + 180.0) % 360.0 - 180.0  # normalisasi ke [-180, 180)
        if _in_sector(deg, start_deg, end_deg) and r < best:
            best = r
    return best
