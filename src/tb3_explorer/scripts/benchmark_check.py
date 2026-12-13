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


def check_map_covers_waypoints(map_yaml_path):
    """Pastikan seluruh waypoint patroli berada di area FREE pada peta hasil SLAM."""
    try:
        import yaml
    except ImportError:
        return True, []

    with open(map_yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(map_yaml_path), meta['image'])
    if not os.path.isfile(pgm_path):
        return False, [f"File gambar peta tidak ditemukan: {meta['image']}"]

    with open(pgm_path, 'rb') as f:
        magic = f.readline().strip()
        if magic != b'P5':
            return False, [f'Format PGM tidak didukung: {magic!r}']
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()  # maxval
        data = f.read()

    with open(os.path.join(PKG_DIR, 'config', 'patrol.yaml'), 'r', encoding='utf-8') as f:
        patrol_cfg = yaml.safe_load(f)['patrol']['ros__parameters']
    wps = patrol_cfg['waypoints']
    names = patrol_cfg.get('names', [])
    ox, oy = meta['origin'][0], meta['origin'][1]
    res = meta['resolution']

    issues = []
    for i in range(0, len(wps), 3):
        wx, wy = wps[i], wps[i + 1]
        label = names[i // 3] if i // 3 < len(names) else f'WP#{i // 3 + 1}'
        px = int((wx - ox) / res)
        py = h - 1 - int((wy - oy) / res)
        if not (0 <= px < w and 0 <= py < h):
            issues.append(f'{label} ({wx}, {wy}): di luar batas peta')
        elif data[py * w + px] <= 250:
            issues.append(f'{label} ({wx}, {wy}): belum FREE (val={data[py * w + px]})')
    return len(issues) == 0, issues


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
        wp_ok, wp_issues = check_map_covers_waypoints(map_yaml)
        print(f'[{"PASS" if wp_ok else "FAIL"}] Cek cakupan waypoint patroli di peta')
        for issue in wp_issues:
            print(f'  - {issue}')
        all_ok &= wp_ok
    else:
        print('[INFO] maps/gudang.yaml belum ada — jalankan Fase 1 & map_saver_cli terlebih dahulu.')

    sys.exit(0 if all_ok else 1)


if __name__ == '__main__':
    main()
