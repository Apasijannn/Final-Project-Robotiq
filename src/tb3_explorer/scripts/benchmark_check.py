"""Skrip QA & pengecekan kesiapan proyek (Pemilik: #9 Integration QA, Benchmark & Docs).

Jalankan tanpa perlu menyalakan Gazebo:
    python3 scripts/benchmark_check.py
"""
import os
import subprocess
import sys

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def run_step(label, cmd):
    res = subprocess.run(cmd, cwd=PKG_DIR, capture_output=True, text=True)
    ok = res.returncode == 0
    status = 'PASS' if ok else 'FAIL'
    print(f'[{status}] {label}')
    if not ok:
        if res.stdout.strip():
            print(res.stdout.strip())
        if res.stderr.strip():
            print(res.stderr.strip())
    return ok


def main():
    checks = [
        ('Validasi geometri gudang.sdf (#2)', [sys.executable, 'worlds/validate_world.py']),
        ('Unit test LiDAR perception (#3)', [sys.executable, 'test/test_lidar_perception.py']),
        ('Unit test Explorer state machine (#4)', [sys.executable, 'test/test_explorer_logic.py']),
        ('Unit test Patrol utils (#8/#9)', [sys.executable, 'test/test_patrol_utils.py']),
    ]

    all_ok = True
    for label, cmd in checks:
        all_ok &= run_step(label, cmd)

    required_configs = [
        'config/explorer.yaml',
        'config/slam.yaml',
        'config/nav2.yaml',
        'config/patrol.yaml',
    ]
    for cfg in required_configs:
        exists = os.path.isfile(os.path.join(PKG_DIR, cfg))
        print(f'[{"PASS" if exists else "FAIL"}] Cek file konfigurasi {cfg}')
        all_ok &= exists

    map_yaml = os.path.join(PKG_DIR, 'maps', 'gudang.yaml')
    if os.path.isfile(map_yaml):
        print('[PASS] Peta Fase 1 tersedia: maps/gudang.yaml (siap Fase 2)')
    else:
        print('[INFO] maps/gudang.yaml belum ada — jalankan Fase 1 & map_saver_cli terlebih dahulu.')

    sys.exit(0 if all_ok else 1)


if __name__ == '__main__':
    main()
