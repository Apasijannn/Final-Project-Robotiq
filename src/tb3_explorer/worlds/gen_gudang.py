#!/usr/bin/env python3
"""Deterministic Gazebo Harmonic SDF 1.9 generator for the 10 x 8 m warehouse world.

Owner: Anggota #2 (World Generator & Geometry QA)

Generates ``gudang.sdf`` matching the team's 10 x 8 m layout (x in [-5.0, 5.0],
y in [-1.0, 7.0], interior x in [-4.9, 4.9], y in [-0.9, 6.9]) with six floor
zones, three storage racks (Rak A/B/C), valuable-goods partition room, safe,
crate stacks, packing conveyor, packing/office desk with monitor, charging dock,
and non-collidable floor/gate markings.

Usage:
    python3 worlds/gen_gudang.py
    python3 worlds/gen_gudang.py --output /path/to/gudang.sdf
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable


RGBA = tuple[float, float, float, float]
Vec3 = tuple[float, float, float]
Pose6 = tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class BoxPart:
    """Axis-aligned or yaw-rotated box component inside a static model."""

    name: str
    pose: Pose6
    size: Vec3
    color: RGBA
    collidable: bool = True
    cast_shadows: bool = False


@dataclass(frozen=True)
class CylinderPart:
    """Cylinder component inside a static model."""

    name: str
    pose: Pose6
    radius: float
    length: float
    color: RGBA
    collidable: bool = True
    cast_shadows: bool = False


Part = BoxPart | CylinderPart


@dataclass(frozen=True)
class StaticModel:
    """Static Gazebo model composed of one or more box/cylinder parts."""

    name: str
    pose: Pose6 = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    parts: tuple[Part, ...] = field(default_factory=tuple)


# Palette (muted industrial warehouse tones)
COLOR_WALL: RGBA = (0.58, 0.61, 0.65, 1.0)
COLOR_CHARCOAL: RGBA = (0.20, 0.22, 0.25, 1.0)
COLOR_BLUE_RACK: RGBA = (0.12, 0.34, 0.72, 1.0)
COLOR_WOOD: RGBA = (0.56, 0.39, 0.24, 1.0)
COLOR_ORANGE: RGBA = (0.85, 0.44, 0.14, 1.0)
COLOR_BROWN_BOX: RGBA = (0.64, 0.43, 0.25, 1.0)
COLOR_RED_BOX: RGBA = (0.76, 0.18, 0.18, 1.0)
COLOR_GREEN_BEACON: RGBA = (0.15, 0.78, 0.36, 1.0)
COLOR_BLACK_SCREEN: RGBA = (0.08, 0.09, 0.11, 1.0)
COLOR_SILVER: RGBA = (0.75, 0.78, 0.82, 1.0)
COLOR_YELLOW_STRIPE: RGBA = (0.94, 0.76, 0.08, 1.0)

# Floor zone visual colors
COLOR_ZONA_DOCK: RGBA = (0.28, 0.76, 0.45, 0.90)
COLOR_ZONA_PENERIMAAN: RGBA = (0.96, 0.80, 0.62, 0.85)
COLOR_ZONA_BERNILAI: RGBA = (0.93, 0.71, 0.72, 0.85)
COLOR_ZONA_RAK: RGBA = (0.68, 0.78, 0.95, 0.85)
COLOR_ZONA_PENGEMASAN: RGBA = (0.83, 0.75, 0.91, 0.85)
COLOR_ZONA_PENGIRIMAN: RGBA = (0.76, 0.90, 0.76, 0.85)

COLOR_GATE_PANEL: RGBA = (0.72, 0.75, 0.78, 0.45)
COLOR_GATE_ORANGE: RGBA = (0.90, 0.46, 0.14, 1.0)
COLOR_GATE_GREEN: RGBA = (0.20, 0.72, 0.36, 1.0)


def _fmt_floats(values: Iterable[float]) -> str:
    """Format floats deterministically without '-0.0' artifacts."""
    formatted = []
    for val in values:
        clean = 0.0 if abs(val) < 1e-12 else float(val)
        formatted.append(f'{clean:.6g}')
    return ' '.join(formatted)


def _material_xml(color: RGBA) -> list[str]:
    r, g, b, a = color
    ambient = _fmt_floats((r * 0.75, g * 0.75, b * 0.75, a))
    diffuse = _fmt_floats((r, g, b, a))
    specular = '0.15 0.15 0.15 1'
    return [
        '          <material>',
        f'            <ambient>{ambient}</ambient>',
        f'            <diffuse>{diffuse}</diffuse>',
        f'            <specular>{specular}</specular>',
        '          </material>',
    ]


def _geometry_xml(part: Part) -> list[str]:
    if isinstance(part, BoxPart):
        return [
            '          <geometry>',
            f'            <box><size>{_fmt_floats(part.size)}</size></box>',
            '          </geometry>',
        ]
    return [
        '          <geometry>',
        '            <cylinder>',
        f'              <radius>{_fmt_floats((part.radius,))}</radius>',
        f'              <length>{_fmt_floats((part.length,))}</length>',
        '            </cylinder>',
        '          </geometry>',
    ]


def _render_model(model: StaticModel) -> list[str]:
    lines = [
        f'    <model name="{model.name}">',
        '      <static>true</static>',
        f'      <pose>{_fmt_floats(model.pose)}</pose>',
        '      <link name="link">',
    ]
    for part in model.parts:
        pose_str = _fmt_floats(part.pose)
        geom_lines = _geometry_xml(part)
        if part.collidable:
            lines.append(f'        <collision name="{part.name}_collision">')
            lines.append(f'          <pose>{pose_str}</pose>')
            lines.extend(geom_lines)
            lines.append('        </collision>')
        lines.append(f'        <visual name="{part.name}_visual">')
        lines.append(f'          <pose>{pose_str}</pose>')
        lines.append(f'          <cast_shadows>{"true" if part.cast_shadows else "false"}</cast_shadows>')
        lines.extend(geom_lines)
        lines.extend(_material_xml(part.color))
        lines.append('        </visual>')
    lines.extend([
        '      </link>',
        '    </model>',
    ])
    return lines


def _build_rack_model(name: str, x_center: float, y_center: float = 3.50) -> StaticModel:
    """Build a storage rack (0.40 x 3.00 x 1.50 m) with 3 stacked cardboard boxes."""
    parts: list[Part] = [
        BoxPart(
            name='rack_body',
            pose=(0.0, 0.0, 0.75, 0.0, 0.0, 0.0),
            size=(0.40, 3.00, 1.50),
            color=COLOR_BLUE_RACK,
            collidable=True,
        )
    ]
    box_colors = (COLOR_BROWN_BOX, COLOR_ORANGE, COLOR_BROWN_BOX)
    for idx, (dy, color) in enumerate(zip((-0.95, 0.0, 0.95), box_colors), start=1):
        parts.append(
            BoxPart(
                name=f'kardus_{idx}',
                pose=(0.0, dy, 1.67, 0.0, 0.0, 0.0),
                size=(0.34, 0.56, 0.34),
                color=color,
                collidable=True,
            )
        )
    return StaticModel(
        name=name,
        pose=(x_center, y_center, 0.0, 0.0, 0.0, 0.0),
        parts=tuple(parts),
    )


def _build_conveyor_model() -> StaticModel:
    """Build packaging conveyor along the east wall (x in [4.40, 4.90], y in [2.20, 5.20])."""
    parts: list[Part] = [
        BoxPart(
            name='conveyor_body',
            pose=(4.65, 3.70, 0.325, 0.0, 0.0, 0.0),
            size=(0.50, 3.00, 0.65),
            color=COLOR_CHARCOAL,
            collidable=True,
        )
    ]
    belt_boxes = (
        (2.60, COLOR_ORANGE),
        (3.35, COLOR_BROWN_BOX),
        (4.10, COLOR_RED_BOX),
        (4.80, COLOR_BROWN_BOX),
    )
    for idx, (y_pos, color) in enumerate(belt_boxes, start=1):
        parts.append(
            BoxPart(
                name=f'paket_{idx}',
                pose=(4.65, y_pos, 0.80, 0.0, 0.0, 0.0),
                size=(0.30, 0.34, 0.30),
                color=color,
                collidable=True,
            )
        )
    return StaticModel(name='conveyor_pengemasan', parts=tuple(parts))


def _build_models() -> list[StaticModel]:
    """Return all deterministic warehouse models in fixed order."""
    models: list[StaticModel] = [
        # Perimeter walls (10 x 8 m outer envelope, interior x in [-4.9, 4.9], y in [-0.9, 6.9])
        StaticModel(
            name='dinding_utara',
            parts=(BoxPart('wall', (0.0, 7.0, 1.0, 0.0, 0.0, 0.0), (10.2, 0.2, 2.0), COLOR_WALL),),
        ),
        StaticModel(
            name='dinding_selatan',
            parts=(BoxPart('wall', (0.0, -1.0, 1.0, 0.0, 0.0, 0.0), (10.2, 0.2, 2.0), COLOR_WALL),),
        ),
        StaticModel(
            name='dinding_barat',
            parts=(BoxPart('wall', (-5.0, 3.0, 1.0, 0.0, 0.0, 0.0), (0.2, 7.8, 2.0), COLOR_WALL),),
        ),
        StaticModel(
            name='dinding_timur',
            parts=(BoxPart('wall', (5.0, 3.0, 1.0, 0.0, 0.0, 0.0), (0.2, 7.8, 2.0), COLOR_WALL),),
        ),

        # Valuable-goods room partition walls (1.20 m doorway x in [-3.65, -2.45])
        StaticModel(
            name='dinding_bernilai_timur',
            parts=(BoxPart('wall', (-2.375, 5.625, 1.0, 0.0, 0.0, 0.0), (0.15, 2.55, 2.0), COLOR_WALL),),
        ),
        StaticModel(
            name='dinding_bernilai_selatan',
            parts=(BoxPart('wall', (-4.275, 4.425, 1.0, 0.0, 0.0, 0.0), (1.25, 0.15, 2.0), COLOR_WALL),),
        ),

        # Safe / vault in NW corner (Ruang Barang Bernilai)
        StaticModel(
            name='lemari_besi',
            parts=(
                BoxPart('safe_body', (-4.30, 6.65, 0.70, 0.0, 0.0, 0.0), (1.20, 0.50, 1.40), COLOR_CHARCOAL),
                BoxPart(
                    'safe_handle',
                    (-4.30, 6.395, 0.75, 0.0, 0.0, 0.0),
                    (0.24, 0.01, 0.04),
                    COLOR_SILVER,
                    collidable=False,
                ),
            ),
        ),

        # Crate stacks in Penerimaan (single static model with flush base crates + top crates)
        StaticModel(
            name='tumpukan_peti',
            parts=(
                BoxPart('peti_bawah_selatan', (-4.50, 1.9375, 0.30, 0.0, 0.0, 0.0), (0.80, 0.775, 0.60), COLOR_ORANGE),
                BoxPart('peti_bawah_utara', (-4.50, 2.7125, 0.30, 0.0, 0.0, 0.0), (0.80, 0.775, 0.60), COLOR_BROWN_BOX),
                BoxPart('peti_atas_selatan', (-4.50, 1.9375, 0.775, 0.0, 0.0, 0.0), (0.42, 0.42, 0.35), COLOR_RED_BOX),
                BoxPart('peti_atas_utara', (-4.50, 2.7125, 0.775, 0.0, 0.0, 0.0), (0.42, 0.42, 0.35), COLOR_RED_BOX),
            ),
        ),

        # Charging dock west of spawn (0.60 m clearance from spawn (0, 0))
        StaticModel(
            name='dock_station',
            parts=(
                BoxPart('dock_body', (-0.70, -0.30, 0.30, 0.0, 0.0, 0.0), (0.20, 1.20, 0.60), COLOR_CHARCOAL),
                CylinderPart('dock_beacon', (-0.70, 0.15, 0.725, 0.0, 0.0, 0.0), 0.06, 0.25, COLOR_GREEN_BEACON),
                BoxPart(
                    'dock_contact_strip',
                    (-0.598, -0.30, 0.10, 0.0, 0.0, 0.0),
                    (0.004, 0.45, 0.06),
                    COLOR_SILVER,
                    collidable=False,
                ),
            ),
        ),

        # Three parallel storage racks (1.20 m aisles at x = -0.1 and x = +1.5)
        _build_rack_model('rak_a', -0.90),
        _build_rack_model('rak_b', 0.70),
        _build_rack_model('rak_c', 2.30),

        # Packaging conveyor along east wall
        _build_conveyor_model(),

        # Packing / office desk with monitor in NE corner
        StaticModel(
            name='meja_pengemasan',
            parts=(
                BoxPart('desk_body', (4.40, 6.65, 0.375, 0.0, 0.0, 0.0), (1.00, 0.50, 0.75), COLOR_WOOD),
                BoxPart('monitor_stand', (4.40, 6.72, 0.765, 0.0, 0.0, 0.0), (0.14, 0.14, 0.03), COLOR_CHARCOAL),
                BoxPart('monitor_screen', (4.40, 6.72, 0.95, 0.0, 0.0, 0.0), (0.52, 0.06, 0.34), COLOR_BLACK_SCREEN),
            ),
        ),

        # Visual-only non-collidable floor zones & safety markings
        StaticModel(
            name='zona_dock',
            parts=(BoxPart('floor_mark', (0.0, -0.20, 0.001, 0.0, 0.0, 0.0), (1.20, 1.40, 0.002), COLOR_ZONA_DOCK, collidable=False),),
        ),
        StaticModel(
            name='zona_penerimaan',
            parts=(BoxPart('floor_mark', (-3.65, 1.30, 0.001, 0.0, 0.0, 0.0), (2.50, 4.40, 0.002), COLOR_ZONA_PENERIMAAN, collidable=False),),
        ),
        StaticModel(
            name='zona_barang_bernilai',
            parts=(BoxPart('floor_mark', (-3.65, 5.675, 0.001, 0.0, 0.0, 0.0), (2.50, 2.45, 0.002), COLOR_ZONA_BERNILAI, collidable=False),),
        ),
        StaticModel(
            name='zona_rak',
            parts=(BoxPart('floor_mark', (0.70, 3.50, 0.001, 0.0, 0.0, 0.0), (4.40, 3.60, 0.002), COLOR_ZONA_RAK, collidable=False),),
        ),
        StaticModel(
            name='zona_pengemasan',
            parts=(BoxPart('floor_mark', (3.95, 4.525, 0.001, 0.0, 0.0, 0.0), (1.90, 4.75, 0.002), COLOR_ZONA_PENGEMASAN, collidable=False),),
        ),
        StaticModel(
            name='zona_pengiriman',
            parts=(BoxPart('floor_mark', (3.95, 0.575, 0.001, 0.0, 0.0, 0.0), (1.90, 2.95, 0.002), COLOR_ZONA_PENGIRIMAN, collidable=False),),
        ),
        StaticModel(
            name='marka_garis_kuning',
            parts=(BoxPart('stripe', (0.25, 1.10, 0.0025, 0.0, 0.0, 0.0), (5.20, 0.08, 0.002), COLOR_YELLOW_STRIPE, collidable=False),),
        ),

        # Visual-only rolling gate trim on west (Penerimaan) & east (Pengiriman) inner walls
        StaticModel(
            name='gerbang_penerimaan',
            parts=(
                BoxPart('panel', (-4.895, 0.40, 0.90, 0.0, 0.0, 0.0), (0.01, 1.80, 1.80), COLOR_GATE_PANEL, collidable=False),
                BoxPart('jamb_selatan', (-4.892, -0.47, 0.90, 0.0, 0.0, 0.0), (0.012, 0.06, 1.80), COLOR_GATE_ORANGE, collidable=False),
                BoxPart('jamb_utara', (-4.892, 1.27, 0.90, 0.0, 0.0, 0.0), (0.012, 0.06, 1.80), COLOR_GATE_ORANGE, collidable=False),
            ),
        ),
        StaticModel(
            name='gerbang_pengiriman',
            parts=(
                BoxPart('panel', (4.895, 0.40, 0.90, 0.0, 0.0, 0.0), (0.01, 1.80, 1.80), COLOR_GATE_PANEL, collidable=False),
                BoxPart('jamb_selatan', (4.892, -0.47, 0.90, 0.0, 0.0, 0.0), (0.012, 0.06, 1.80), COLOR_GATE_GREEN, collidable=False),
                BoxPart('jamb_utara', (4.892, 1.27, 0.90, 0.0, 0.0, 0.0), (0.012, 0.06, 1.80), COLOR_GATE_GREEN, collidable=False),
            ),
        ),
    ]
    return models


def generate_sdf() -> str:
    """Return the complete deterministic SDF 1.9 XML string for world 'gudang'."""
    lines = [
        '<?xml version="1.0" ?>',
        '<!-- Generated deterministically by worlds/gen_gudang.py — do not edit manually. -->',
        '<sdf version="1.9">',
        '  <world name="gudang">',
        '    <physics name="1ms" type="ignored">',
        '      <max_step_size>0.001</max_step_size>',
        '      <real_time_factor>1.0</real_time_factor>',
        '    </physics>',
        '',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>',
        '',
        '    <gravity>0 0 -9.8</gravity>',
        '',
        '    <gui fullscreen="0">',
        '      <camera name="user_camera">',
        '        <pose>0.0 -4.5 9.5 0 0.85 1.57</pose>',
        '      </camera>',
        '    </gui>',
        '',
        '    <scene>',
        '      <ambient>0.65 0.65 0.65 1</ambient>',
        '      <background>0.85 0.88 0.92 1</background>',
        '      <shadows>false</shadows>',
        '    </scene>',
        '',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 12 0 0 0</pose>',
        '      <diffuse>0.85 0.85 0.85 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <attenuation>',
        '        <range>1000</range>',
        '        <constant>0.9</constant>',
        '        <linear>0.01</linear>',
        '        <quadratic>0.001</quadratic>',
        '      </attenuation>',
        '      <direction>-0.3 0.2 -0.9</direction>',
        '    </light>',
        '',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="link">',
        '        <collision name="collision">',
        '          <geometry>',
        '            <plane>',
        '              <normal>0 0 1</normal>',
        '              <size>30 30</size>',
        '            </plane>',
        '          </geometry>',
        '          <surface>',
        '            <friction>',
        '              <ode>',
        '                <mu>100</mu>',
        '                <mu2>50</mu2>',
        '              </ode>',
        '            </friction>',
        '          </surface>',
        '        </collision>',
        '        <visual name="visual">',
        '          <cast_shadows>false</cast_shadows>',
        '          <geometry>',
        '            <plane>',
        '              <normal>0 0 1</normal>',
        '              <size>30 30</size>',
        '            </plane>',
        '          </geometry>',
        '          <material>',
        '            <ambient>0.78 0.79 0.80 1</ambient>',
        '            <diffuse>0.82 0.83 0.84 1</diffuse>',
        '            <specular>0.05 0.05 0.05 1</specular>',
        '          </material>',
        '        </visual>',
        '      </link>',
        '    </model>',
    ]

    for model in _build_models():
        lines.append('')
        lines.extend(_render_model(model))

    lines.extend([
        '  </world>',
        '</sdf>',
        '',
    ])
    return '\n'.join(lines)


def main() -> int:
    default_output = Path(__file__).resolve().parent / 'gudang.sdf'
    parser = argparse.ArgumentParser(description='Generate Gazebo Harmonic SDF for world gudang.')
    parser.add_argument(
        '--output',
        type=Path,
        default=default_output,
        help=f'Output SDF file path (default: {default_output})',
    )
    args = parser.parse_args()

    sdf_content = generate_sdf()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(sdf_content, encoding='utf-8')
    print(f'Generated {args.output} ({len(sdf_content)} bytes)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
