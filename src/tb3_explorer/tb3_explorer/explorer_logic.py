"""Logika state machine explorer murni (Pemilik: #4 Exploration State Machine).

State machine:
  FORWARD     -> jalan lurus, belum ada dinding di kanan.
  WALL_FOLLOW -> menyusuri dinding kanan dengan kontrol PD (jaga jarak wall_distance).
                 Kalau dinding habis (pintu/sudut luar), belok kanan mengitari ujungnya,
                 jadi robot masuk ke ruangan. Kalau ternyata memutari benda lepas
                 (rak, pilar), robot meninggalkannya dan mencari dinding lain.
  TURN        -> ada halangan di depan, putar di tempat ke sisi yang lebih lega.
  RECOVERY    -> terlalu lama TURN (terjebak di pojok), mundur sebentar lalu TURN lagi.
"""
import math
from dataclasses import dataclass

from tb3_explorer.lidar_perception import sector_min  # noqa: F401 (re-export)

FORWARD = 'FORWARD'
WALL_FOLLOW = 'WALL_FOLLOW'
TURN = 'TURN'
RECOVERY = 'RECOVERY'


@dataclass
class Params:
    forward_speed: float = 0.26   # m/s
    turn_speed: float = 1.0       # rad/s
    safe_distance: float = 0.4    # m, halangan depan lebih dekat dari ini -> TURN
    wall_distance: float = 0.4    # m, jarak ideal ke dinding kanan
    wall_detect: float = 0.8      # m, dinding kanan dianggap ada kalau lebih dekat dari ini
    kp: float = 1.5               # gain kontrol P wall following
    kd: float = 3.0               # peredam zig-zag wall following (reaksi ke perubahan jarak)
    turn_timeout: float = 6.0     # s, TURN lebih lama dari ini -> RECOVERY
    recovery_time: float = 1.5    # s, lama mundur saat RECOVERY
    island_turns: float = 0.75     # putaran ke kanan sebelum dianggap memutari benda lepas


@dataclass
class Memory:
    state: str = FORWARD
    since: float = 0.0     # waktu masuk state sekarang (detik)
    turn_dir: float = 1.0  # +1 = kiri (CCW), -1 = kanan
    recoveries: int = 0    # jumlah kejadian RECOVERY (untuk telemetri)
    last: float = None     # waktu step sebelumnya (detik)
    angular: float = 0.0   # perintah putar sebelumnya (rad/s)
    turned: float = 0.0    # total putaran sejak mulai menyusuri dinding (rad, + = kiri)
    right: float = None    # jarak dinding kanan step sebelumnya (m), None = belum ada
    closing: float = 0.0   # laju perubahan jarak dinding kanan yang dihaluskan (m/s)
    following: bool = False  # sedang menyusuri dinding (tetap True saat TURN di sudut)
    leaving: bool = False    # sedang meninggalkan benda lepas, abaikan dinding kanan
    islands: int = 0         # berapa kali sudah meninggalkan benda lepas


def _clamp(v, limit):
    return max(-limit, min(limit, v))


def step(mem, now, front, left, right, p, rear=math.inf):
    """Satu langkah keputusan. Mengubah mem, mengembalikan (linear_x, angular_z)."""
    # ponytail: putaran ditaksir dari perintah, bukan /odom; cukup untuk hitung 1 putaran.
    dt = now - mem.last if mem.last is not None else 0.0
    mem.turned += mem.angular * dt
    if dt > 0.0 and mem.right is not None and right < p.wall_detect and mem.state == WALL_FOLLOW:
        mem.closing += 0.4 * ((right - mem.right) / dt - mem.closing)
    else:
        mem.closing = 0.0  # dinding baru terlihat / baru selesai putar: mulai dari nol
    mem.right = right if right < p.wall_detect else None
    mem.last = now
    linear, mem.angular = _decide(mem, now, front, left, right, p, rear)
    return linear, mem.angular


def _decide(mem, now, front, left, right, p, rear):

    def enter(state):
        mem.state = state
        mem.since = now

    elapsed = now - mem.since

    if mem.state == RECOVERY:
        if elapsed < p.recovery_time:
            # Jika belakang terhalang dekat, berhenti mundur lebih cepat dan langsung putar.
            if rear < 0.35:
                mem.turn_dir = -mem.turn_dir
                enter(TURN)
                elapsed = 0.0
            else:
                return -0.5 * p.forward_speed, 0.0
        else:
            # Balik arah putar setelah mundur supaya tidak terjebak di loop yang sama.
            mem.turn_dir = -mem.turn_dir
            enter(TURN)
            elapsed = 0.0

    if mem.state == TURN:
        if elapsed > p.turn_timeout:
            mem.recoveries += 1
            enter(RECOVERY)
            return -0.5 * p.forward_speed, 0.0
        if front < 1.5 * p.safe_distance:  # histeresis: putar sampai benar-benar lega
            return 0.0, mem.turn_dir * p.turn_speed
        enter(WALL_FOLLOW if mem.following else FORWARD)

    if front < p.safe_distance:
        # Saat menyusuri dinding kanan selalu putar kiri, supaya dindingnya tetap di kanan.
        mem.turn_dir = 1.0 if mem.following or left >= right else -1.0
        mem.leaving = False
        enter(TURN)
        return 0.0, mem.turn_dir * p.turn_speed

    # Arah keluar digeser sedikit tiap kali, supaya tidak bolak-balik antara dua rak.
    island_limit = p.island_turns + 0.1 * (mem.islands % 4)
    if mem.following and mem.turned < -island_limit * 2 * math.pi:
        mem.following = False  # banyak berputar ke kanan = memutari rak/pilar, bukan ruangan
        mem.leaving = True
        mem.islands += 1

    if not mem.leaving and right < p.wall_detect:
        if not mem.following:
            mem.following = True
            mem.turned = 0.0
        if mem.state != WALL_FOLLOW:
            enter(WALL_FOLLOW)
        # Terlalu dekat dinding kanan (error > 0) -> belok kiri (angular +).
        error = p.wall_distance - right
        angular = _clamp(p.kp * error - p.kd * mem.closing, p.turn_speed)
        # Makin tajam beloknya makin pelan majunya, supaya tidak menyerempet dinding.
        return p.forward_speed * (1.0 - 0.6 * abs(angular) / p.turn_speed), angular

    if mem.following:
        # Dinding habis: mengitari ujungnya dengan radius wall_distance.
        return p.forward_speed, -min(p.forward_speed / p.wall_distance, p.turn_speed)

    if mem.state != FORWARD:
        enter(FORWARD)
    return p.forward_speed, 0.0
