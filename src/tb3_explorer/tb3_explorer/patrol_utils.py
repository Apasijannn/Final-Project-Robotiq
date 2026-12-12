import math


def yaw_to_quaternion_zw(yaw):
    """Konversi yaw (radian) ke komponen kuaternion (z, w) untuk rotasi 2D."""
    half = float(yaw) / 2.0
    return math.sin(half), math.cos(half)


def parse_waypoints(flat, names=()):
    """Ubah daftar datar [x1, y1, yaw1, ...] + daftar nama menjadi [(nama, (x, y, yaw)), ...]."""
    if not flat:
        raise ValueError('waypoints tidak boleh kosong')
    if len(flat) % 3 != 0:
        raise ValueError('waypoints harus kelipatan 3: [x, y, yaw, ...]')
    points = [
        (float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
        for i in range(0, len(flat), 3)
    ]
    clean_names = [n for n in names if n]
    padded = clean_names + [f'WP{i + 1}' for i in range(len(clean_names), len(points))]
    return list(zip(padded, points))


def validate_mission_params(initial_pose, loops, goal_timeout):
    """Validasi parameter misi patroli sebelum dikirim ke Nav2."""
    if len(initial_pose) != 3:
        raise ValueError('initial_pose harus 3 angka: [x, y, yaw]')
    if int(loops) < 1:
        raise ValueError('loops harus >= 1')
    if float(goal_timeout) <= 0.0:
        raise ValueError('goal_timeout harus > 0')
    return (
        (float(initial_pose[0]), float(initial_pose[1]), float(initial_pose[2])),
        int(loops),
        float(goal_timeout),
    )
