#!/usr/bin/env python3
"""Geometry QA & BFS reachability validator for Gazebo Harmonic SDF warehouse worlds.

Owner: Anggota #2 (World Generator & Geometry QA)

Checks implemented:
  1. XML/SDF schema integrity: valid XML, world 'gudang', ground_plane, required
     Gazebo Harmonic system plugins, unique model/link/collision names, finite poses,
     positive box/cylinder dimensions, and supported collision geometries only.
  2. Full SE(3) transform composition (model -> link -> collision, including yaw).
  3. Arena bounds compliance for all non-perimeter collidable obstacles.
  4. LiDAR plane intersection (z = 0.17 m) & minimum obstacle height (>= 0.30 m)
     for any collidable primitive interfering with robot body height [0.01, 0.30] m.
  5. Spawn (0, 0) clearance (>= 0.45 m) and patrol waypoint clearance (>= 0.40 m).
  6. Corridor & doorway width >= 1.00 m between distinct body-interfering models.
  7. Accidental overlap detection between distinct models (ignoring intentional
     perimeter-wall corner joints and same-model stacked components).
  8. Task C BFS geometric reachability on a 0.05 m grid with 0.30 m footprint
     inflation (TurtleBot3 Waffle circumscribed radius 0.22 m + 0.08 m margin).

Limitations (explicitly documented):
  - 2D footprint checks assume collidable boxes/cylinders have zero roll/pitch.
  - BFS proves geometric connectivity on a 0.05 m grid with a 0.30 m circular
    footprint; it does NOT prove SLAM mapping quality, explorer FSM tuning, or
    Nav2 local/global planner success.

Usage:
    python3 worlds/validate_world.py
    python3 worlds/validate_world.py /path/to/world.sdf --patrol-yaml /path/to/patrol.yaml
    python3 worlds/validate_world.py --self-test
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

try:
    import yaml
except ImportError:  # pragma: no cover - stdlib fallback if PyYAML unavailable
    yaml = None


# Official & safety thresholds
WORLD_NAME_EXPECTED = 'gudang'
PERIMETER_NAMES = frozenset({'dinding_utara', 'dinding_selatan', 'dinding_barat', 'dinding_timur'})
REQUIRED_PLUGINS = (
    'gz::sim::systems::Physics',
    'gz::sim::systems::UserCommands',
    'gz::sim::systems::SceneBroadcaster',
    'gz::sim::systems::Sensors',
)
DEFAULT_ARENA_BOUNDS = (-4.9, 4.9, -0.9, 6.9)  # (x_min, x_max, y_min, y_max)
SPAWN_POS = (0.0, 0.0)
SPAWN_MIN_CLEARANCE = 0.45
WAYPOINT_MIN_CLEARANCE = 0.40
MIN_CORRIDOR_WIDTH = 1.00
LIDAR_Z = 0.17
BODY_Z_MIN = 0.01
BODY_Z_MAX = 0.30
MIN_OBSTACLE_HEIGHT = 0.30
GRID_RESOLUTION = 0.05
BFS_ROBOT_RADIUS = 0.30  # TB3 Waffle ~0.22 m physical radius + 0.08 m safety margin
FLUSH_JOINT_TOL = 0.02
OVERLAP_TOL = 1e-3
TILT_TOL = 1e-5
BOUNDS_TOL = 1e-5

DEFAULT_WAYPOINTS: list[tuple[str, float, float]] = [
    ('Penerimaan', -3.3, 0.6),
    ('Barang_Bernilai', -3.5, 5.5),
    ('Masuk_Lorong_1', -0.1, 5.1),
    ('Keluar_Lorong_1', -0.1, 1.9),
    ('Lorong_2', 1.5, 5.1),
    ('Pengemasan', 3.5, 4.6),
    ('Pengiriman', 3.6, 0.4),
    ('Dock', 0.0, 0.0),
]


@dataclass(frozen=True)
class CollisionPrimitive:
    """World-space 2D/Z collision primitive extracted from SDF."""

    model_name: str
    link_name: str
    collision_name: str
    shape: str  # 'box' | 'cylinder' | 'plane'
    cx: float
    cy: float
    cz: float
    hx: float  # half-x for box, radius for cylinder
    hy: float  # half-y for box, radius for cylinder
    hz: float  # half-z
    yaw: float
    z_min: float
    z_max: float

    @property
    def label(self) -> str:
        return f'{self.model_name}/{self.link_name}/{self.collision_name}'

    @property
    def interferes_body(self) -> bool:
        return self.shape != 'plane' and self.z_min < BODY_Z_MAX and self.z_max > BODY_Z_MIN

    def corners(self) -> list[tuple[float, float]]:
        """Return 2D bounding corners (4 corners for box, 8 extreme points for cylinder)."""
        if self.shape == 'box':
            c = math.cos(self.yaw)
            s = math.sin(self.yaw)
            pts: list[tuple[float, float]] = []
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    lx = sx * self.hx
                    ly = sy * self.hy
                    pts.append((self.cx + c * lx - s * ly, self.cy + s * lx + c * ly))
            return pts
        r = self.hx
        return [(self.cx + r, self.cy), (self.cx - r, self.cy), (self.cx, self.cy + r), (self.cx, self.cy - r)]

    def aabb_2d(self) -> tuple[float, float, float, float]:
        """Return axis-aligned 2D bounding box (xmin, xmax, ymin, ymax)."""
        if self.shape == 'box':
            c = abs(math.cos(self.yaw))
            s = abs(math.sin(self.yaw))
            ex = c * self.hx + s * self.hy
            ey = s * self.hx + c * self.hy
            return (self.cx - ex, self.cx + ex, self.cy - ey, self.cy + ey)
        r = self.hx
        return (self.cx - r, self.cx + r, self.cy - r, self.cy + r)


# --- SE(3) math helpers ---

def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mat_mul(a: tuple[tuple[float, float, float], ...], b: tuple[tuple[float, float, float], ...]):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat_vec(m: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _matrix_to_rpy(m: tuple[tuple[float, float, float], ...]) -> tuple[float, float, float]:
    sy = -m[2][0]
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) > 1e-6:
        roll = math.atan2(m[2][1], m[2][2])
        yaw = math.atan2(m[1][0], m[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-m[0][1], m[1][1])
    return roll, pitch, yaw


def _compose_pose(parent_pos, parent_rot, local_pose: tuple[float, ...]):
    lx, ly, lz, lroll, lpitch, lyaw = local_pose
    dx, dy, dz = _mat_vec(parent_rot, (lx, ly, lz))
    pos = (parent_pos[0] + dx, parent_pos[1] + dy, parent_pos[2] + dz)
    rot = _mat_mul(parent_rot, _rpy_to_matrix(lroll, lpitch, lyaw))
    return pos, rot


def _parse_floats(text: str | None, expected_len: int, context: str, errors: list[str]) -> tuple[float, ...] | None:
    if text is None or not text.strip():
        errors.append(f'{context}: missing numeric text (expected {expected_len} floats)')
        return None
    parts = text.strip().split()
    if len(parts) != expected_len:
        errors.append(f'{context}: expected {expected_len} numbers, got {len(parts)} ({text!r})')
        return None
    vals: list[float] = []
    for p in parts:
        try:
            v = float(p)
        except ValueError:
            errors.append(f'{context}: non-numeric value {p!r}')
            return None
        if not math.isfinite(v):
            errors.append(f'{context}: non-finite value {p!r}')
            return None
        vals.append(v)
    return tuple(vals)


def _parse_pose(elem: ET.Element, context: str, errors: list[str]) -> tuple[float, ...] | None:
    pose_el = elem.find('pose')
    if pose_el is None:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    return _parse_floats(pose_el.text, 6, f'{context}/pose', errors)


# --- Exact 2D distance & penetration helpers ---

def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def point_to_primitive_dist(px: float, py: float, prim: CollisionPrimitive) -> float:
    """Return exact 2D Euclidean distance from point (px, py) to primitive footprint (0 if inside)."""
    dx = px - prim.cx
    dy = py - prim.cy
    if prim.shape == 'cylinder':
        return max(0.0, math.hypot(dx, dy) - prim.hx)
    c = math.cos(prim.yaw)
    s = math.sin(prim.yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = _clamp(lx, -prim.hx, prim.hx)
    qy = _clamp(ly, -prim.hy, prim.hy)
    return math.hypot(lx - qx, ly - qy)


def _obb_obb_dist_and_penetration(a: CollisionPrimitive, b: CollisionPrimitive) -> tuple[float, float]:
    """Return (min_2d_distance, penetration_depth) between two 2D OBBs."""
    axes_a = ((math.cos(a.yaw), math.sin(a.yaw)), (-math.sin(a.yaw), math.cos(a.yaw)))
    axes_b = ((math.cos(b.yaw), math.sin(b.yaw)), (-math.sin(b.yaw), math.cos(b.yaw)))
    dcx = b.cx - a.cx
    dcy = b.cy - a.cy

    min_pen = math.inf
    separated = False
    for ax, ay in axes_a + axes_b:
        ra = a.hx * abs(axes_a[0][0] * ax + axes_a[0][1] * ay) + a.hy * abs(axes_a[1][0] * ax + axes_a[1][1] * ay)
        rb = b.hx * abs(axes_b[0][0] * ax + axes_b[0][1] * ay) + b.hy * abs(axes_b[1][0] * ax + axes_b[1][1] * ay)
        proj = abs(dcx * ax + dcy * ay)
        pen = (ra + rb) - proj
        if pen <= 0.0:
            separated = True
            break
        if pen < min_pen:
            min_pen = pen

    if not separated:
        return (0.0, min_pen)

    best_dist = math.inf
    for vx, vy in a.corners():
        d = point_to_primitive_dist(vx, vy, b)
        if d < best_dist:
            best_dist = d
    for vx, vy in b.corners():
        d = point_to_primitive_dist(vx, vy, a)
        if d < best_dist:
            best_dist = d
    return (best_dist, 0.0)


def _obb_cylinder_dist_and_penetration(obb: CollisionPrimitive, cyl: CollisionPrimitive) -> tuple[float, float]:
    dx = cyl.cx - obb.cx
    dy = cyl.cy - obb.cy
    c = math.cos(obb.yaw)
    s = math.sin(obb.yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = _clamp(lx, -obb.hx, obb.hx)
    qy = _clamp(ly, -obb.hy, obb.hy)
    dist_center = math.hypot(lx - qx, ly - qy)
    r = cyl.hx
    if dist_center == 0.0:
        pen = r + min(obb.hx - abs(lx), obb.hy - abs(ly))
        return (0.0, pen)
    if dist_center < r:
        return (0.0, r - dist_center)
    return (dist_center - r, 0.0)


def primitive_pair_dist_and_penetration(a: CollisionPrimitive, b: CollisionPrimitive) -> tuple[float, float]:
    """Return (min_2d_distance, penetration_depth) between two 2D primitives."""
    if a.shape == 'box' and b.shape == 'box':
        return _obb_obb_dist_and_penetration(a, b)
    if a.shape == 'cylinder' and b.shape == 'cylinder':
        dc = math.hypot(a.cx - b.cx, a.cy - b.cy)
        rsum = a.hx + b.hx
        return (0.0, rsum - dc) if dc < rsum else (dc - rsum, 0.0)
    if a.shape == 'box' and b.shape == 'cylinder':
        return _obb_cylinder_dist_and_penetration(a, b)
    return _obb_cylinder_dist_and_penetration(b, a)


# --- Waypoint loading ---

def load_waypoints(patrol_yaml: Path | None) -> list[tuple[str, float, float]]:
    """Load patrol waypoints from YAML (with stdlib fallback if PyYAML is absent)."""
    if patrol_yaml is None or not patrol_yaml.is_file():
        return list(DEFAULT_WAYPOINTS)

    text = patrol_yaml.read_text(encoding='utf-8')
    coords: list[float] = []
    names: list[str] = []

    if yaml is not None:
        data = yaml.safe_load(text) or {}
        params = data.get('patrol', {}).get('ros__parameters', {})
        coords = [float(x) for x in params.get('waypoints', [])]
        names = [str(n) for n in params.get('names', [])]
    else:  # pragma: no cover
        import ast
        import re
        wp_match = re.search(r'waypoints:\s*\[([^\]]+)\]', text, re.DOTALL)
        nm_match = re.search(r'names:\s*\[([^\]]+)\]', text, re.DOTALL)
        if wp_match:
            coords = [float(x) for x in ast.literal_eval(f'[{wp_match.group(1)}]')]
        if nm_match:
            names = [str(x) for x in ast.literal_eval(f'[{nm_match.group(1)}]')]

    if not coords or len(coords) % 3 != 0:
        return list(DEFAULT_WAYPOINTS)

    result: list[tuple[str, float, float]] = []
    for i in range(len(coords) // 3):
        wp_name = names[i] if i < len(names) else f'WP{i + 1}'
        result.append((wp_name, coords[3 * i], coords[3 * i + 1]))
    return result


# --- SDF Parsing & Validation ---

def parse_sdf_world(sdf_path: Path) -> tuple[list[CollisionPrimitive], list[str]]:
    """Parse SDF XML, validate schema/transforms, and return extracted collision primitives."""
    errors: list[str] = []
    if not sdf_path.is_file():
        return [], [f'SDF file not found: {sdf_path}']

    try:
        tree = ET.parse(sdf_path)
    except ET.ParseError as exc:
        return [], [f'Invalid XML in {sdf_path}: {exc}']

    root = tree.getroot()
    if root.tag != 'sdf':
        errors.append(f'Root tag must be <sdf>, got <{root.tag}>')
        return [], errors

    world = root.find('world')
    if world is None:
        errors.append('Missing <world> element inside <sdf>')
        return [], errors

    world_name = world.attrib.get('name', '')
    if world_name != WORLD_NAME_EXPECTED:
        errors.append(f'World name must be {WORLD_NAME_EXPECTED!r}, got {world_name!r}')

    found_plugins = {p.attrib.get('name', '') for p in world.findall('plugin')}
    for req in REQUIRED_PLUGINS:
        if req not in found_plugins:
            errors.append(f'Missing required Gazebo Harmonic system plugin: {req}')

    primitives: list[CollisionPrimitive] = []
    seen_models: set[str] = set()
    has_ground_plane = False

    for model in world.findall('model'):
        m_name = model.attrib.get('name', '').strip()
        if not m_name:
            errors.append('Found <model> with empty name attribute')
            continue
        if m_name in seen_models:
            errors.append(f'Duplicate model name: {m_name!r}')
            continue
        seen_models.add(m_name)

        m_pose = _parse_pose(model, f'model[{m_name}]', errors)
        if m_pose is None:
            continue
        m_pos, m_rot = _compose_pose((0.0, 0.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), m_pose)

        seen_links: set[str] = set()
        for link in model.findall('link'):
            l_name = link.attrib.get('name', '').strip()
            if not l_name:
                errors.append(f'model[{m_name}]: <link> has empty name attribute')
                continue
            if l_name in seen_links:
                errors.append(f'model[{m_name}]: duplicate link name {l_name!r}')
                continue
            seen_links.add(l_name)

            l_pose = _parse_pose(link, f'model[{m_name}]/link[{l_name}]', errors)
            if l_pose is None:
                continue
            l_pos, l_rot = _compose_pose(m_pos, m_rot, l_pose)

            seen_collisions: set[str] = set()
            for col in link.findall('collision'):
                c_name = col.attrib.get('name', '').strip()
                if not c_name:
                    errors.append(f'model[{m_name}]/link[{l_name}]: <collision> has empty name')
                    continue
                if c_name in seen_collisions:
                    errors.append(f'model[{m_name}]/link[{l_name}]: duplicate collision name {c_name!r}')
                    continue
                seen_collisions.add(c_name)

                ctx = f'{m_name}/{l_name}/{c_name}'
                c_pose = _parse_pose(col, ctx, errors)
                if c_pose is None:
                    continue
                w_pos, w_rot = _compose_pose(l_pos, l_rot, c_pose)
                roll, pitch, yaw = _matrix_to_rpy(w_rot)

                geom = col.find('geometry')
                if geom is None or len(list(geom)) != 1:
                    errors.append(f'{ctx}: <collision> must contain <geometry> with exactly 1 shape')
                    continue

                shape_el = list(geom)[0]
                shape = shape_el.tag

                if shape == 'plane':
                    if m_name != 'ground_plane':
                        errors.append(f'{ctx}: <plane> collision only allowed in ground_plane')
                        continue
                    has_ground_plane = True
                    primitives.append(
                        CollisionPrimitive(
                            model_name=m_name,
                            link_name=l_name,
                            collision_name=c_name,
                            shape='plane',
                            cx=w_pos[0],
                            cy=w_pos[1],
                            cz=w_pos[2],
                            hx=0.0,
                            hy=0.0,
                            hz=0.0,
                            yaw=yaw,
                            z_min=w_pos[2],
                            z_max=w_pos[2],
                        )
                    )
                    continue

                if abs(roll) > TILT_TOL or abs(pitch) > TILT_TOL:
                    errors.append(
                        f'{ctx}: non-zero roll/pitch ({roll:.4f}, {pitch:.4f} rad) not supported for 2D collision QA'
                    )
                    continue

                if shape == 'box':
                    size_el = shape_el.find('size')
                    size = _parse_floats(size_el.text if size_el is not None else None, 3, f'{ctx}/box/size', errors)
                    if size is None:
                        continue
                    sx, sy, sz = size
                    if sx <= 0.0 or sy <= 0.0 or sz <= 0.0:
                        errors.append(f'{ctx}: box size must be > 0, got {size}')
                        continue
                    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
                    primitives.append(
                        CollisionPrimitive(
                            model_name=m_name,
                            link_name=l_name,
                            collision_name=c_name,
                            shape='box',
                            cx=w_pos[0],
                            cy=w_pos[1],
                            cz=w_pos[2],
                            hx=hx,
                            hy=hy,
                            hz=hz,
                            yaw=yaw,
                            z_min=w_pos[2] - hz,
                            z_max=w_pos[2] + hz,
                        )
                    )
                elif shape == 'cylinder':
                    rad_el = shape_el.find('radius')
                    len_el = shape_el.find('length')
                    rad_val = _parse_floats(rad_el.text if rad_el is not None else None, 1, f'{ctx}/cylinder/radius', errors)
                    len_val = _parse_floats(len_el.text if len_el is not None else None, 1, f'{ctx}/cylinder/length', errors)
                    if rad_val is None or len_val is None:
                        continue
                    radius, length = rad_val[0], len_val[0]
                    if radius <= 0.0 or length <= 0.0:
                        errors.append(f'{ctx}: cylinder radius/length must be > 0, got ({radius}, {length})')
                        continue
                    hz = length * 0.5
                    primitives.append(
                        CollisionPrimitive(
                            model_name=m_name,
                            link_name=l_name,
                            collision_name=c_name,
                            shape='cylinder',
                            cx=w_pos[0],
                            cy=w_pos[1],
                            cz=w_pos[2],
                            hx=radius,
                            hy=radius,
                            hz=hz,
                            yaw=yaw,
                            z_min=w_pos[2] - hz,
                            z_max=w_pos[2] + hz,
                        )
                    )
                else:
                    errors.append(f'{ctx}: unsupported collision geometry <{shape}> (only box/cylinder supported)')

    if not has_ground_plane:
        errors.append('Missing static ground_plane model with <plane> collision')

    return primitives, errors


def _infer_arena_bounds(primitives: list[CollisionPrimitive]) -> tuple[float, float, float, float]:
    """Derive interior arena bounds from perimeter walls if present, else fallback."""
    by_name = {p.model_name: p for p in primitives if p.model_name in PERIMETER_NAMES}
    if len(by_name) == 4:
        x_min = by_name['dinding_barat'].aabb_2d()[1]
        x_max = by_name['dinding_timur'].aabb_2d()[0]
        y_min = by_name['dinding_selatan'].aabb_2d()[3]
        y_max = by_name['dinding_utara'].aabb_2d()[2]
        if x_min < x_max and y_min < y_max:
            return (x_min, x_max, y_min, y_max)
    return DEFAULT_ARENA_BOUNDS


def _check_bounds(obstacles: list[CollisionPrimitive], bounds: tuple[float, float, float, float], errors: list[str]) -> None:
    x_min, x_max, y_min, y_max = bounds
    for p in obstacles:
        if p.model_name in PERIMETER_NAMES:
            continue
        for cx, cy in p.corners():
            if cx < x_min - BOUNDS_TOL or cx > x_max + BOUNDS_TOL or cy < y_min - BOUNDS_TOL or cy > y_max + BOUNDS_TOL:
                errors.append(
                    f'{p.label}: out of arena bounds at ({cx:.3f}, {cy:.3f}); '
                    f'expected x in [{x_min:.2f}, {x_max:.2f}], y in [{y_min:.2f}, {y_max:.2f}]'
                )
                break


def _check_lidar_and_height(obstacles: list[CollisionPrimitive], errors: list[str]) -> None:
    for p in obstacles:
        if not p.interferes_body:
            continue
        if not (p.z_min <= LIDAR_Z <= p.z_max):
            errors.append(
                f'{p.label}: interferes with robot body z=[{BODY_Z_MIN:.2f}, {BODY_Z_MAX:.2f}] m '
                f'(z=[{p.z_min:.3f}, {p.z_max:.3f}] m) but misses LiDAR plane z={LIDAR_Z:.2f} m'
            )
            continue
        if p.z_max < MIN_OBSTACLE_HEIGHT - 1e-6:
            errors.append(
                f'{p.label}: top height {p.z_max:.3f} m is below minimum obstacle height {MIN_OBSTACLE_HEIGHT:.2f} m'
            )


def _check_point_clearance(
    name: str,
    px: float,
    py: float,
    min_req: float,
    body_obstacles: list[CollisionPrimitive],
    bounds: tuple[float, float, float, float],
    errors: list[str],
) -> float:
    x_min, x_max, y_min, y_max = bounds
    if px < x_min or px > x_max or py < y_min or py > y_max:
        errors.append(f'{name} ({px:.2f}, {py:.2f}) is outside arena interior [{x_min:.2f}, {x_max:.2f}] x [{y_min:.2f}, {y_max:.2f}]')
    best_dist = math.inf
    best_prim: CollisionPrimitive | None = None
    for p in body_obstacles:
        d = point_to_primitive_dist(px, py, p)
        if d < best_dist:
            best_dist = d
            best_prim = p
    if best_dist < min_req - 1e-6 and best_prim is not None:
        errors.append(
            f'{name} ({px:.2f}, {py:.2f}) clearance is {best_dist:.3f} m from {best_prim.label}, '
            f'below minimum {min_req:.2f} m'
        )
    return best_dist


def _check_corridors_and_overlaps(obstacles: list[CollisionPrimitive], errors: list[str]) -> list[tuple[str, str, float]]:
    """Check accidental inter-model overlaps and narrow gaps (< 1.0 m) between distinct models."""
    by_model: dict[str, list[CollisionPrimitive]] = {}
    for p in obstacles:
        by_model.setdefault(p.model_name, []).append(p)

    # 1. Accidental overlap between any collidable primitives of distinct models
    n = len(obstacles)
    for i in range(n):
        a = obstacles[i]
        for j in range(i + 1, n):
            b = obstacles[j]
            if a.model_name == b.model_name:
                continue
            if a.model_name in PERIMETER_NAMES and b.model_name in PERIMETER_NAMES:
                continue
            z_overlap = min(a.z_max, b.z_max) - max(a.z_min, b.z_min)
            if z_overlap <= OVERLAP_TOL:
                continue
            dist2d, pen2d = primitive_pair_dist_and_penetration(a, b)
            if dist2d == 0.0 and pen2d > OVERLAP_TOL:
                errors.append(
                    f'Accidental overlap between {a.label} and {b.label} at '
                    f'~({(a.cx + b.cx) * 0.5:.2f}, {(a.cy + b.cy) * 0.5:.2f}): '
                    f'XY penetration={pen2d:.4f} m, Z overlap={z_overlap:.4f} m'
                )

    # 2. Corridor / doorway / trap-gap width (>= 1.0 m) between distinct body-interfering models
    model_names = sorted(by_model.keys())
    measured_gaps: list[tuple[str, str, float]] = []
    for i in range(len(model_names)):
        m1 = model_names[i]
        prims1 = [p for p in by_model[m1] if p.interferes_body]
        if not prims1:
            continue
        for j in range(i + 1, len(model_names)):
            m2 = model_names[j]
            if m1 in PERIMETER_NAMES and m2 in PERIMETER_NAMES:
                continue
            prims2 = [p for p in by_model[m2] if p.interferes_body]
            if not prims2:
                continue
            min_dist = math.inf
            for p1 in prims1:
                for p2 in prims2:
                    d, _ = primitive_pair_dist_and_penetration(p1, p2)
                    if d < min_dist:
                        min_dist = d
            if min_dist > FLUSH_JOINT_TOL:
                measured_gaps.append((m1, m2, min_dist))
                if min_dist < MIN_CORRIDOR_WIDTH - 1e-6:
                    errors.append(
                        f'Narrow corridor/gap between {m1} and {m2}: {min_dist:.3f} m < minimum {MIN_CORRIDOR_WIDTH:.2f} m'
                    )
    return measured_gaps


def _run_bfs_reachability(
    bounds: tuple[float, float, float, float],
    body_obstacles: list[CollisionPrimitive],
    waypoints: list[tuple[str, float, float]],
    errors: list[str],
) -> tuple[int, int, int]:
    """Task C: 0.05 m geometric occupancy grid + 4-neighbor BFS from spawn."""
    x_min, x_max, y_min, y_max = bounds
    nx = max(1, int(round((x_max - x_min) / GRID_RESOLUTION)))
    ny = max(1, int(round((y_max - y_min) / GRID_RESOLUTION)))
    blocked = bytearray(nx * ny)

    for p in body_obstacles:
        ax0, ax1, ay0, ay1 = p.aabb_2d()
        ix0 = max(0, int(math.floor((ax0 - BFS_ROBOT_RADIUS - x_min) / GRID_RESOLUTION)))
        ix1 = min(nx - 1, int(math.ceil((ax1 + BFS_ROBOT_RADIUS - x_min) / GRID_RESOLUTION)))
        iy0 = max(0, int(math.floor((ay0 - BFS_ROBOT_RADIUS - y_min) / GRID_RESOLUTION)))
        iy1 = min(ny - 1, int(math.ceil((ay1 + BFS_ROBOT_RADIUS - y_min) / GRID_RESOLUTION)))
        for iy in range(iy0, iy1 + 1):
            cy = y_min + (iy + 0.5) * GRID_RESOLUTION
            row_off = iy * nx
            for ix in range(ix0, ix1 + 1):
                if blocked[row_off + ix]:
                    continue
                cx = x_min + (ix + 0.5) * GRID_RESOLUTION
                if point_to_primitive_dist(cx, cy, p) < BFS_ROBOT_RADIUS:
                    blocked[row_off + ix] = 1

    def to_cell(wx: float, wy: float) -> tuple[int, int] | None:
        if wx < x_min or wx > x_max or wy < y_min or wy > y_max:
            return None
        ix = min(nx - 1, max(0, int((wx - x_min) / GRID_RESOLUTION)))
        iy = min(ny - 1, max(0, int((wy - y_min) / GRID_RESOLUTION)))
        return (ix, iy)

    spawn_cell = to_cell(*SPAWN_POS)
    if spawn_cell is None:
        errors.append(f'BFS: spawn {SPAWN_POS} is outside grid bounds')
        return (nx, ny, 0)
    if blocked[spawn_cell[1] * nx + spawn_cell[0]]:
        errors.append(f'BFS: spawn cell {spawn_cell} at {SPAWN_POS} is blocked after {BFS_ROBOT_RADIUS:.2f} m inflation')
        return (nx, ny, 0)

    visited = bytearray(nx * ny)
    q: deque[tuple[int, int]] = deque([spawn_cell])
    visited[spawn_cell[1] * nx + spawn_cell[0]] = 1
    reachable_cells = 0

    while q:
        cx, cy = q.popleft()
        reachable_cells += 1
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx_i, ny_i = cx + dx, cy + dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny:
                idx = ny_i * nx + nx_i
                if not blocked[idx] and not visited[idx]:
                    visited[idx] = 1
                    q.append((nx_i, ny_i))

    for wp_name, wx, wy in waypoints:
        cell = to_cell(wx, wy)
        if cell is None:
            errors.append(f'BFS: waypoint {wp_name} ({wx:.2f}, {wy:.2f}) is outside arena bounds')
            continue
        idx = cell[1] * nx + cell[0]
        if blocked[idx]:
            errors.append(f'BFS: waypoint {wp_name} ({wx:.2f}, {wy:.2f}) is blocked under {BFS_ROBOT_RADIUS:.2f} m footprint')
        elif not visited[idx]:
            errors.append(f'BFS: waypoint {wp_name} ({wx:.2f}, {wy:.2f}) is unreachable / isolated from spawn {SPAWN_POS}')

    return (nx, ny, reachable_cells)


def validate_world(
    sdf_path: Path,
    patrol_yaml: Path | None = None,
    waypoints_override: list[tuple[str, float, float]] | None = None,
) -> tuple[bool, dict]:
    """Run all Geometry QA + BFS checks on sdf_path. Returns (passed, report_dict)."""
    primitives, errors = parse_sdf_world(sdf_path)
    obstacles = [p for p in primitives if p.shape != 'plane']
    body_obstacles = [p for p in obstacles if p.interferes_body]
    bounds = _infer_arena_bounds(primitives)
    waypoints = list(waypoints_override) if waypoints_override is not None else load_waypoints(patrol_yaml)

    if not errors:
        _check_bounds(obstacles, bounds, errors)
        _check_lidar_and_height(obstacles, errors)
        spawn_clear = _check_point_clearance(
            'Spawn', SPAWN_POS[0], SPAWN_POS[1], SPAWN_MIN_CLEARANCE, body_obstacles, bounds, errors
        )
        wp_clearances: list[tuple[str, float]] = []
        for wp_name, wx, wy in waypoints:
            d = _check_point_clearance(
                f'Waypoint {wp_name}', wx, wy, WAYPOINT_MIN_CLEARANCE, body_obstacles, bounds, errors
            )
            wp_clearances.append((wp_name, d))
        gaps = _check_corridors_and_overlaps(obstacles, errors)
        nx, ny, reachable_cells = _run_bfs_reachability(bounds, body_obstacles, waypoints, errors)
    else:
        spawn_clear = 0.0
        wp_clearances = []
        gaps = []
        nx, ny, reachable_cells = (0, 0, 0)

    report = {
        'sdf_path': str(sdf_path),
        'bounds': bounds,
        'collidable_count': len(obstacles),
        'body_obstacle_count': len(body_obstacles),
        'spawn_clearance': spawn_clear,
        'waypoint_clearances': wp_clearances,
        'min_corridor_gap': min((g[2] for g in gaps), default=math.inf),
        'bfs_grid': (nx, ny),
        'bfs_reachable_cells': reachable_cells,
        'errors': errors,
    }
    return (len(errors) == 0, report)


def _print_report(passed: bool, report: dict) -> None:
    b = report['bounds']
    print(f"World QA: {report['sdf_path']}")
    print(f"  Arena interior     : x=[{b[0]:.2f}, {b[1]:.2f}], y=[{b[2]:.2f}, {b[3]:.2f}]")
    print(f"  Collidable parts   : {report['collidable_count']} ({report['body_obstacle_count']} body-interfering)")
    if report['errors']:
        print(f"  Status             : FAIL ({len(report['errors'])} error(s))")
        for err in report['errors']:
            print(f"    [FAIL] {err}")
    else:
        nx, ny = report['bfs_grid']
        print(f"  Spawn clearance    : {report['spawn_clearance']:.3f} m (min {SPAWN_MIN_CLEARANCE:.2f} m)")
        print(f"  Min model gap      : {report['min_corridor_gap']:.3f} m (min {MIN_CORRIDOR_WIDTH:.2f} m)")
        print(f"  BFS grid ({GRID_RESOLUTION:.2f} m)  : {nx} x {ny}, reachable={report['bfs_reachable_cells']} cells")
        for wp_name, d in report['waypoint_clearances']:
            print(f"    [PASS] Waypoint {wp_name:<16} clearance={d:.3f} m (BFS reachable)")
        print('  Limitations        : 2D footprint assumes zero roll/pitch; BFS proves geometric')
        print('                       connectivity (0.05 m grid, 0.30 m radius), not SLAM/Nav2.')
        print('  Status             : PASS')


# --- Fixture Self-Tests (valid & invalid scenarios in temp directory) ---

def _make_minimal_world(extra_models_xml: str, world_name: str = 'gudang') -> str:
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{world_name}">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
      </link>
    </model>
    <model name="dinding_utara"><static>true</static><link name="l"><collision name="c"><pose>0 7 1 0 0 0</pose><geometry><box><size>10.2 0.2 2.0</size></box></geometry></collision></link></model>
    <model name="dinding_selatan"><static>true</static><link name="l"><collision name="c"><pose>0 -1 1 0 0 0</pose><geometry><box><size>10.2 0.2 2.0</size></box></geometry></collision></link></model>
    <model name="dinding_barat"><static>true</static><link name="l"><collision name="c"><pose>-5 3 1 0 0 0</pose><geometry><box><size>0.2 7.8 2.0</size></box></geometry></collision></link></model>
    <model name="dinding_timur"><static>true</static><link name="l"><collision name="c"><pose>5 3 1 0 0 0</pose><geometry><box><size>0.2 7.8 2.0</size></box></geometry></collision></link></model>
    {extra_models_xml}
  </world>
</sdf>
"""


def _box_model(name: str, pose: str, size: str) -> str:
    return (
        f'<model name="{name}"><static>true</static><link name="l">'
        f'<collision name="c"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry></collision>'
        f'</link></model>'
    )


def _cyl_model(name: str, pose: str, radius: float, length: float) -> str:
    return (
        f'<model name="{name}"><static>true</static><link name="l">'
        f'<collision name="c"><pose>{pose}</pose><geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry></collision>'
        f'</link></model>'
    )


def run_self_tests(default_sdf: Path, patrol_yaml: Path) -> int:
    """Execute 13 valid & invalid geometry QA fixture tests without touching gudang.sdf."""
    wp_origin = [('Origin', 0.0, 0.0), ('North', 0.0, 2.0)]
    results: list[tuple[str, bool, str]] = []

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)

        def check_case(label: str, xml_text: str | None, expect_pass: bool, wps=None, substr: str = ''):
            if xml_text is None:
                ok, rep = validate_world(default_sdf, patrol_yaml=patrol_yaml)
            else:
                p = tmp / f'{len(results)}.sdf'
                p.write_text(xml_text, encoding='utf-8')
                ok, rep = validate_world(p, waypoints_override=wps or wp_origin)
            matched = ok == expect_pass and (not substr or any(substr.lower() in e.lower() for e in rep['errors']))
            detail = 'ok' if matched else f'expected pass={expect_pass} substr={substr!r}, got ok={ok}, errors={rep["errors"]}'
            results.append((label, matched, detail))

        # 1. Production gudang.sdf + 8 patrol.yaml waypoints
        check_case('1. Production gudang.sdf + 8 patrol waypoints', None, True)

        # 2. Valid rotated 45 deg box & cylinder
        check_case(
            '2. Valid 45-deg rotated box + cylinder',
            _make_minimal_world(
                _box_model('rak_rot', '2.0 2.0 0.5 0 0 0.785398', '0.4 1.2 1.0')
                + _cyl_model('pilar_1', '-2.0 2.0 0.5 0 0 0', 0.25, 1.0)
            ),
            True,
        )

        # 3. Spawn blocked (< 0.45 m)
        check_case(
            '3. Spawn blocked (< 0.45 m)',
            _make_minimal_world(_box_model('blocker', '0.40 0.0 0.3 0 0 0', '0.2 0.4 0.6')),
            False,
            substr='spawn',
        )

        # 4. Narrow corridor (< 1.0 m)
        check_case(
            '4. Narrow corridor (0.75 m < 1.0 m)',
            _make_minimal_world(
                _box_model('rak_1', '-0.575 3.0 0.5 0 0 0', '0.4 2.0 1.0')
                + _box_model('rak_2', '0.575 3.0 0.5 0 0 0', '0.4 2.0 1.0')
            ),
            False,
            substr='narrow corridor',
        )

        # 5a. Low obstacle below LiDAR (height 0.12 m)
        check_case(
            '5a. Low obstacle below LiDAR (0.12 m)',
            _make_minimal_world(_box_model('curb', '2.0 2.0 0.06 0 0 0', '0.5 0.5 0.12')),
            False,
            substr='lidar',
        )

        # 5b. Sub-minimum obstacle (height 0.22 m < 0.30 m)
        check_case(
            '5b. Sub-minimum obstacle height (0.22 m < 0.30 m)',
            _make_minimal_world(_box_model('low_box', '2.0 2.0 0.11 0 0 0', '0.5 0.5 0.22')),
            False,
            substr='minimum obstacle height',
        )

        # 6. Overhanging obstacle above LiDAR (z in [0.20, 0.45])
        check_case(
            '6. Low overhanging obstacle above LiDAR (z=[0.20, 0.45])',
            _make_minimal_world(_box_model('overhang', '2.0 2.0 0.325 0 0 0', '0.5 0.5 0.25')),
            False,
            substr='lidar',
        )

        # 7. Waypoint blocked
        check_case(
            '7. Waypoint blocked by obstacle',
            _make_minimal_world(_box_model('wp_block', '0.0 2.1 0.5 0 0 0', '0.4 0.4 1.0')),
            False,
            substr='waypoint',
        )

        # 8. Sealed isolated room with waypoint inside
        check_case(
            '8. Sealed isolated room (BFS unreachable)',
            _make_minimal_world(
                _box_model('room_s', '-3.9 4.5 1.0 0 0 0', '2.0 0.2 2.0')
                + _box_model('room_e', '-2.8 5.7 1.0 0 0 0', '0.2 2.4 2.0')
            ),
            False,
            wps=[('Origin', 0.0, 0.0), ('Trapped', -3.8, 5.7)],
            substr='unreachable',
        )

        # 9. Rotated 45-deg box whose rotated corner breaks spawn clearance (axis-aligned half-diag = 0.707 m > 0.55)
        check_case(
            '9. Rotated 45-deg box corner violates spawn clearance',
            _make_minimal_world(_box_model('rot_trap', '0.85 0.0 0.5 0 0 0.785398', '0.70 0.70 1.0')),
            False,
            substr='spawn',
        )

        # 10. Accidental overlap between distinct models
        check_case(
            '10. Accidental overlap between two models',
            _make_minimal_world(
                _box_model('m_a', '2.0 2.0 0.5 0 0 0', '0.8 0.8 1.0')
                + _box_model('m_b', '2.4 2.0 0.5 0 0 0', '0.8 0.8 1.0')
            ),
            False,
            substr='overlap',
        )

        # 11. Out-of-bounds obstacle
        check_case(
            '11. Out-of-bounds obstacle',
            _make_minimal_world(_box_model('outside', '6.0 2.0 0.5 0 0 0', '0.4 0.4 1.0')),
            False,
            substr='out of arena bounds',
        )

        # 12. Unsupported geometry (<sphere>) & duplicate model name
        check_case(
            '12. Unsupported <sphere> geometry & duplicate model',
            _make_minimal_world(
                '<model name="dup"><static>true</static><link name="l"><collision name="c">'
                '<geometry><sphere><radius>0.3</radius></sphere></geometry></collision></link></model>'
                + _box_model('dup', '2.0 2.0 0.5 0 0 0', '0.4 0.4 1.0')
            ),
            False,
            substr='unsupported collision geometry',
        )

        # 13. Visual-only marking at spawn (0, 0) must NOT fail
        check_case(
            '13. Visual-only non-collidable floor mark at spawn passes',
            _make_minimal_world(
                '<model name="marka_spawn"><static>true</static><link name="l"><visual name="v">'
                '<pose>0 0 0.001 0 0 0</pose><geometry><box><size>1.0 1.0 0.002</size></box></geometry>'
                '</visual></link></model>'
            ),
            True,
        )

    passed_all = all(ok for _, ok, _ in results)
    for label, ok, detail in results:
        print(f'[{"PASS" if ok else "FAIL"}] {label}' + ('' if ok else f' -> {detail}'))
    print(f'Self-test summary: {sum(ok for _, ok, _ in results)}/{len(results)} passed')
    return 0 if passed_all else 1


def main() -> int:
    worlds_dir = Path(__file__).resolve().parent
    default_sdf = worlds_dir / 'gudang.sdf'
    default_patrol = worlds_dir.parent / 'config' / 'patrol.yaml'

    parser = argparse.ArgumentParser(description='Validate SDF warehouse geometry and BFS reachability.')
    parser.add_argument('sdf_path', nargs='?', type=Path, default=default_sdf, help=f'SDF file (default: {default_sdf})')
    parser.add_argument('--patrol-yaml', type=Path, default=default_patrol, help=f'Patrol YAML (default: {default_patrol})')
    parser.add_argument('--self-test', action='store_true', help='Run valid/invalid geometry fixture tests')
    args = parser.parse_args()

    if args.self_test:
        return run_self_tests(args.sdf_path, args.patrol_yaml)

    passed, report = validate_world(args.sdf_path, patrol_yaml=args.patrol_yaml)
    _print_report(passed, report)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
