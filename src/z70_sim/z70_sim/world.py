"""MuJoCo 3D physics, dual calibrated cameras, ArUco ID68 wrist marker, Roborock firmware state machine, and HTTP/SSE sidecar."""
from __future__ import annotations

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import queue
import secrets
import struct
import tempfile
import threading
import time
from typing import Any
import urllib.error
import urllib.request
import uuid
import zlib

import cv2
import mujoco
import numpy as np

from ament_index_python.packages import get_package_share_directory
from z70_description import arm_model as hand
from z70_description.arm_model import (
    HAND_STEP_M,
    JOINT_STEP_DEG,
    LIMITS,
    POSES,
    vendor_check,
    vendor_forward,
    vendor_inverse,
)
from z70_driver.driver import app_to_urdf
from z70_sim.pickup_geometry import PickupGeometry, jaw_sections, soft_shape, dodeca_assets
from z70_manipulation import perception, planner
from z70_manipulation.executor import OBJECT_SIZE_M

# RGB values rendered under ambient=0.82 + directional=0.22 light so OpenCV HSV falls inside config/colors.yaml
COLOR_RGBA = {
    'yellow': (1.0, 0.72, 0.0, 1.0),
    'orange': (1.0, 0.36, 0.0, 1.0),
    'green': (0.0, 0.85, 0.15, 1.0),
    'blue': (0.0, 0.35, 1.0, 1.0),
    'purple': (0.82, 0.12, 0.88, 1.0),
    # Realistic muted garment tones for cloth generalization
    'grey': (0.56, 0.55, 0.52, 1.0),
    'charcoal': (0.28, 0.29, 0.31, 1.0),
    'black': (0.12, 0.12, 0.13, 1.0),
    'denim': (0.26, 0.36, 0.52, 1.0),
    'navy': (0.13, 0.19, 0.32, 1.0),
    'beige': (0.74, 0.68, 0.58, 1.0),
    'olive': (0.35, 0.40, 0.28, 1.0),
}
DEFAULT_OBJECTS = (
    dict(name='yellow', color='yellow', x=0.68, y=0.0, z=OBJECT_SIZE_M / 2),
    dict(name='purple', color='purple', x=0.72, y=0.14, z=OBJECT_SIZE_M / 2),
    dict(name='blue', color='blue', x=0.66, y=-0.14, z=OBJECT_SIZE_M / 2),
)
WASHING_MACHINE_DROP_M = (-3.85, -0.30)
DEFAULT_GARMENTS = (
    dict(name='sock_living', color='orange', category='sock', shape='box', size=(0.025, 0.030, 0.008), x=-0.125, y=-0.55, z=0.008),
    dict(name='towel_corridor', color='green', category='towel', shape='box', size=(0.030, 0.110, 0.008), x=1.18, y=-0.075, z=0.008),
)
APARTMENT_ROOMS = (
    dict(id=49977281, segment_id=1, name='Corridor'),
    dict(id=49977308, segment_id=2, name='Kitchen'),
    dict(id=49977237, segment_id=4, name='Living room'),
    dict(id=49977266, segment_id=5, name='Bedroom'),
    dict(id=49977297, segment_id=6, name='Bathroom'),
)
_APARTMENT_ORIGIN = (-4.55, -2.15)
_APARTMENT_SHAPE = (132, 231)
_APARTMENT_PIXELS_B64 = (
    'eNrt3L3OgyAYBWCYvjgZJuNkOhkm4tT7v7NPbW2V+gMKAi/nLKYxGp9AUF+wjCFI0PDOIgkzn+YBE8wo0oEJJphRKjNhPsEEk7Ay'
    'D2Y/WoFJqM+CCWZiSkrMbpf5jBdaruVdBnLErNZe1zl/8MdR2q0MO4vL6S+C63RzpjDItsA8pY9YMKvjxKo0YE7OpJllYTD4dmCC'
    'CSaYNzK1mhhZ5hNMMMEE8y5mnzyYmbSmvqyCaqf9JPRT0JZzWSDQtj/7fg8vd+YH52tm7mJueItrZSJuetztTHWJyZJhLlJI0yyZ'
    '7w6cCtM4OtOyM6TMtOjrqTHnVupMZs9cJhEms2UuZxaSYhb0mQM0ZqZyxWRgUmKej2+mOh8wwQQTTDBTYoosmNz3i1gUTFHFzFSZ'
    'MJXKgel5mAWTFlMYrLIkMNKK9/62JcHkG5W9L3NcHJv+UxDbZb6sYIIJJphgXnzhFDkwq+qIycAEE0www420FJjV8X0TTDDBBNNP'
    'OXqTWZG7oYCZGXNer7X8Zj4hZv/Kyfjrqv/+VlcncydMKeW0na+Ovo85lWzbrbO4YSq5+B2CObYY88rUE4S5m8tMKQMwKyHuZnoD'
    '7s4WgQnmSaaUfHafostcuBJknnneuY8pOHfCVJEzbc/ikuklPpnfZ1Wzb/sSZyoWPD6ZzRQqzAeY1JkNOSZfq5XQYw51FL1NG4rM'
    'sU3rumnmPJrMHtqsJjyTr/4H5unTxcqcJhnGXD9P3EpnyYTZj0L1MBARZ46ps1CyPBpTd4JJiMnAJOQEM/k75yeM0W9NhiAO8g+i'
    'mXBS'
)


def _xyaxes(R: np.ndarray) -> str:
    return f'{R[0, 0]:.8f} {R[1, 0]:.8f} {R[2, 0]:.8f} {R[0, 1]:.8f} {R[1, 1]:.8f} {R[2, 1]:.8f}'


def _distortion_maps(width: int, height: int, fx: float, fy: float, cx: float, cy: float, k1: float, k2: float):
    ud, vd = np.meshgrid(np.arange(width, dtype=np.float32), np.arange(height, dtype=np.float32))
    xd = (ud - cx) / fx
    yd = (vd - cy) / fy
    x, y = xd.copy(), yd.copy()
    for _ in range(10):
        r2 = x * x + y * y
        s = 1.0 + k1 * r2 + k2 * r2 * r2
        x, y = xd / s, yd / s
    return (fx * x + cx).astype(np.float32), (fy * y + cy).astype(np.float32)


def _write_floor_texture(path: Path) -> None:
    if path.is_file():
        return
    rng = np.random.default_rng(42)
    tex = np.full((1024, 1024), 195, dtype=np.uint8)
    for _ in range(4000):
        cx_t, cy_t = rng.integers(5, 1019, size=2)
        rad = int(rng.integers(2, 7))
        val = int(rng.integers(90, 245))
        cv2.circle(tex, (int(cx_t), int(cy_t)), rad, val, -1)
    for i in range(0, 1024, 64):
        cv2.line(tex, (i, 0), (i, 1023), 140, 2)
        cv2.line(tex, (0, i), (1023, i), 140, 2)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR))


def encode_v1_map(
    robot_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    dock_pose: tuple[float, float] = (-1.2, 0.0),
    width: int = 120,
    height: int = 120,
    origin: tuple[float, float] = (-3.0, -3.0),
    resolution: float = 0.05,
    preset: str = 'two_room',
) -> bytes:
    """Encode a valid Roborock V1 LiDAR map with segmented rooms, walls, robot pose, and dock."""
    if preset == 'apartment':
        origin = _APARTMENT_ORIGIN
        height, width = _APARTMENT_SHAPE
        pixels = np.frombuffer(zlib.decompress(base64.b64decode(_APARTMENT_PIXELS_B64)), dtype=np.uint8).reshape(
            height, width
        )
    else:
        pixels = np.zeros((height, width), dtype=np.uint8)
        # Interior floor: segment 1 (left half: Living Room) and segment 2 (right half: Study)
        # Segment pixel encoding: (segment_id << 3) | 7
        seg1 = (1 << 3) | 7  # 15
        seg2 = (2 << 3) | 7  # 23
        pixels[4 : height - 4, 4 : width // 2] = seg1
        pixels[4 : height - 4, width // 2 : width - 4] = seg2
        # Outer walls: (pixel & 7) == 1
        pixels[3, 3 : width - 3] = 1
        pixels[height - 4, 3 : width - 3] = 1
        pixels[3 : height - 3, 3] = 1
        pixels[3 : height - 3, width - 4] = 1

    def block(kind: int, data: bytes, extra: bytes = b'') -> bytes:
        return struct.pack('<HHI', kind, 8 + len(extra), len(data)) + extra + data

    left_cells = int(round(origin[0] / resolution))
    top_cells = int(round(origin[1] / resolution))
    image_blk = block(2, pixels.tobytes(), struct.pack('<iiII', top_cells, left_cells, height, width))
    rx_mm = int(round(robot_pose[0] * 1000))
    ry_mm = int(round(robot_pose[1] * 1000))
    ryaw_deg = int(round(math.degrees(robot_pose[2])))
    robot_blk = block(8, struct.pack('<iii', rx_mm, ry_mm, ryaw_deg))
    dock_blk = block(1, struct.pack('<ii', int(round(dock_pose[0] * 1000)), int(round(dock_pose[1] * 1000))))
    obstacles = b''.join(struct.pack('<HHIHH', kind, 12, 0, 0, 0) for kind in (12, 15, 16))
    body = image_blk + robot_blk + dock_blk + obstacles + struct.pack('<HHI', 1024, 8, 20)
    header = b'rr' + struct.pack('<HI', 20, len(body) + 20) + bytes(12)
    raw = header + body
    return raw + hashlib.sha1(raw).digest()


REACH_LIMIT_M = 0.367


class SimWorld:
    """Thread-safe MuJoCo world & Roborock Saros Z70 firmware emulator."""

    def __init__(
        self,
        objects: list[dict[str, Any]] | tuple[dict[str, Any], ...] = DEFAULT_OBJECTS,
        map_preset: str = 'apartment',
        sim_profile: str = 'sim_oracle',
        switch_blackout_s: float = 0.35,
        step_loss_prob: float = 0.0,
        inject_latency: bool = False,
        rng_seed: int = 0,
        realtime_deploy: bool = False,
    ):
        if sim_profile not in ('sim_oracle', 'sim_z70', 'sim_stress'):
            raise ValueError(f'Unknown sim_profile: {sim_profile}')
        self.realtime_deploy = realtime_deploy
        self.lock = threading.RLock()
        self.map_preset = map_preset
        self.sim_profile = sim_profile
        self.enforce_rc_arm_exclusion = sim_profile in ('sim_z70', 'sim_stress')
        self.jaw_lateral_offset_m = 0.036 if sim_profile in ('sim_z70', 'sim_stress') else 0.0
        self.rc_active = False
        self.switch_blackout_s = float(switch_blackout_s)
        self.step_loss_prob = float(step_loss_prob) if sim_profile == 'sim_stress' else 0.0
        self.inject_latency = bool(inject_latency)
        self._rng = np.random.default_rng(rng_seed)
        self._camera_switched_at = -1e9
        self.objects_spec = [dict(o) for o in objects]
        desc_share = Path(get_package_share_directory('z70_description'))
        self.mesh_dir = desc_share / 'meshes/cad'
        self.cal, self.cad, self.hand_cfg = hand.CAL, hand.CAD, hand.CONFIG
        self.front_cam = perception.front_camera()
        self.gripper_info = perception.gripper_camera_info()

        scratch = Path(tempfile.gettempdir()) / 'z70_sim'
        self.floor_tex_path = scratch / 'sim_floor_vo.png'
        _write_floor_texture(self.floor_tex_path)

        self.front_maps = _distortion_maps(
            self.front_cam.width,
            self.front_cam.height,
            self.front_cam.f,
            self.front_cam.f,
            self.front_cam.cx,
            self.front_cam.cy,
            self.front_cam.k1,
            self.front_cam.k2,
        )
        g_k = self.gripper_info['camera_matrix']['data']
        g_d = self.gripper_info['distortion_coefficients']['data']
        self.gripper_maps = _distortion_maps(
            int(self.gripper_info['image_width']),
            int(self.gripper_info['image_height']),
            float(g_k[0]),
            float(g_k[4]),
            float(g_k[2]),
            float(g_k[5]),
            float(g_d[0]),
            float(g_d[1]),
        )

        self.xml = self._build_mjcf()
        if any(soft_shape(o) and o.get('shape') != 'cloth' for o in self.objects_spec):
            self.xml = self.xml.replace('</asset>', dodeca_assets(OBJECT_SIZE_M) + '</asset>')
        if sim_profile != 'sim_oracle' and any(soft_shape(o) for o in self.objects_spec):
            for side in ('left', 'right'):
                assets, probes = jaw_sections(self.mesh_dir/f'cad_jaw_{side}_clearance.stl', side)
                self.xml = self.xml.replace('</asset>', assets + '</asset>')
                marker = f'<geom name="jaw_{side}_visual"'
                self.xml = self.xml.replace(marker, probes + marker)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.scn_option = mujoco.MjvOption()
        # Visibility follows physical occlusion in both cameras, including ID68.
        self.scn_option.geomgroup[:] = 1

        self._renderer_front: mujoco.Renderer | None = None
        self._renderer_gripper: mujoco.Renderer | None = None
        self._render_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='z70_sim_render')
        self.dock = (0.832, 0.041) if self.map_preset == 'apartment' else (-1.2, 0.0)
        self.map_sequence = 1
        self.map_saved_at = int(time.time() * 1000)
        self.pickup = None
        if sim_profile != 'sim_oracle' and any(soft_shape(o) for o in self.objects_spec):
            self.pickup = PickupGeometry(self)
        self.reset()

    def _build_mjcf(self) -> str:
        cam = self.front_cam
        R_front_mj = cam.R.T @ np.diag([1.0, -1.0, -1.0])
        front_xy = _xyaxes(R_front_mj)

        C_grip, R_grip_mount = planner.CAD_MOUNT
        if self.sim_profile in ('sim_z70', 'sim_stress'):
            # Place gripper optical center at the clear underside lens face (y=0, x=0.046, z=-0.016)
            # so open jaws (90 deg) stay clear of the top edge and closed jaws (0 deg) show just the tip edges,
            # matching real Z70 gripper camera framing without mesh clipping.
            C_grip = np.array([0.046, 0.0, -0.016])
            R_grip_mount = R_grip_mount + np.array([
                math.radians(float(self.cal.get('gripper_roll_deg', 0.0))),
                math.radians(float(self.cal.get('gripper_pitch_down_deg', 0.0)) + 2.0),
                math.radians(float(self.cal.get('gripper_yaw_deg', 0.0))),
            ])
        R_grip_opt = hand.rpy(R_grip_mount) @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        R_grip_mj = R_grip_opt @ np.diag([1.0, -1.0, -1.0])
        grip_xy = _xyaxes(R_grip_mj)
        grip_pos = f'{C_grip[0]} {C_grip[1]} {C_grip[2]}'
        g_k = self.gripper_info['camera_matrix']['data']
        fx_g, fy_g, cx_g, cy_g = float(g_k[0]), float(g_k[4]), float(g_k[2]), float(g_k[5])

        M_pos = f'{hand.MARK_C[0]} {hand.MARK_C[1]} {hand.MARK_C[2]}'
        M_xy = _xyaxes(hand.MARK_R)

        arm_yaw_rad = math.radians(self.cal['arm_yaw_deg'])
        R_vendor = hand.rpy([0.0, 0.0, arm_yaw_rad])
        vendor_xy = _xyaxes(R_vendor)
        vendor_pos = f"{self.cal['arm_origin_x_m']} {self.cal['arm_origin_y_m'] + self.jaw_lateral_offset_m} {self.cal['arm_origin_z_m']}"

        sh = self.cad['shoulder_in_vendor_m']
        sh_pos = f'{sh[0]} {sh[1]} {sh[2]}'
        m3_off_rad = math.radians(-self.cal['measured_M3_offset_deg'])
        R_m3 = hand.rpy([0.0, m3_off_rad, 0.0])
        m3_xy = _xyaxes(R_m3)
        R_m4 = hand.rpy([0.0, -m3_off_rad, 0.0])
        m4_xy = _xyaxes(R_m4)
        l1 = float(self.cad['L1_m'])
        l2 = float(self.cad['L2_m'])

        object_bodies = []
        for idx_obj, obj in enumerate(self.objects_spec):
            base_rgba = COLOR_RGBA.get(obj['color'], (1.0, 0.7, 0.0, 1.0))
            rgba = ' '.join(map(str, base_rgba))
            shade = lambda f: ' '.join(f'{max(0.0, min(1.0, c * f)):.3f}' for c in base_rgba[:3]) + f' {base_rgba[3]}'
            gtype = obj.get('shape', 'cylinder')
            z0 = obj.get('z', self._object_half_z(obj))
            if gtype == 'cloth':
                # Generic procedural crumpled/folded cloth parameterized purely by (sx, sy, sz) and seed — no garment if/elif.
                sx, sy, sz = obj.get('size', (0.035, 0.065, 0.012))
                crng = np.random.default_rng(int(obj.get('cloth_seed', idx_obj + 17)))
                f1x, f1y = float(crng.uniform(-0.30, 0.30) * sx), float(crng.uniform(-0.25, 0.25) * sy)
                f2x, f2y = float(crng.uniform(-0.35, 0.35) * sx), float(crng.uniform(-0.30, 0.30) * sy)
                e1z, e2z = float(crng.uniform(-0.25, 0.25)), float(crng.uniform(-0.30, 0.30))
                drape_side = -1.0 if crng.random() < 0.5 else 1.0
                geoms_xml = (
                    f'<geom name="geom_obj_{obj["name"]}" type="box" size="{sx:.4f} {sy:.4f} {sz:.4f}" rgba="{rgba}" friction="1.2 0.02 0.005" condim="4"/>\n'
                    f'      <geom name="geom_obj_{obj["name"]}_fold1" type="box" pos="{f1x:.4f} {f1y:.4f} {sz*0.52:.4f}" euler="0.06 -0.05 {e1z:.3f}" size="{sx*0.64:.4f} {sy*0.60:.4f} {sz*0.54:.4f}" rgba="{shade(0.87)}" contype="0" conaffinity="0"/>\n'
                    f'      <geom name="geom_obj_{obj["name"]}_fold2" type="ellipsoid" pos="{f2x:.4f} {f2y:.4f} {sz*0.48:.4f}" euler="0 0 {e2z:.3f}" size="{sx*0.70:.4f} {sy*0.42:.4f} {sz*0.88:.4f}" rgba="{shade(0.80)}" contype="0" conaffinity="0"/>\n'
                    f'      <geom name="geom_obj_{obj["name"]}_drape" type="capsule" fromto="{drape_side*sx*0.65:.4f} {-sy*0.30:.4f} {sz*0.18:.4f} {drape_side*sx*1.18:.4f} {sy*0.42:.4f} {sz*0.12:.4f}" size="{sz*0.78:.4f}" rgba="{shade(0.92)}" contype="0" conaffinity="0"/>\n'
                    f'      <geom name="geom_obj_{obj["name"]}_ridge" type="capsule" fromto="0 {-sy*0.60:.4f} {sz*0.92:.4f} 0 {sy*0.60:.4f} {sz*0.92:.4f}" size="{sz*0.44:.4f}" rgba="{shade(1.07)}" contype="0" conaffinity="0"/>'
                )
            elif soft_shape(obj):
                geoms_xml = (f'<geom name="geom_obj_{obj["name"]}" type="mesh" mesh="foam_0" '
                             f'rgba="{rgba}" friction="1.2 0.02 0.005" condim="4"/>')
            elif gtype == 'box':
                sx, sy, sz = obj.get('size', (0.03, 0.03, 0.008))
                geoms_xml = f'<geom name="geom_obj_{obj["name"]}" type="box" size="{sx} {sy} {sz}" rgba="{rgba}" friction="1.2 0.02 0.005" condim="4"/>'
            else:
                r = float(obj.get('radius', OBJECT_SIZE_M / 2))
                h = float(obj.get('half_height', r))
                geoms_xml = f'<geom name="geom_obj_{obj["name"]}" type="cylinder" size="{r} {h}" rgba="{rgba}" friction="1.2 0.02 0.005" condim="4"/>'
            object_bodies.append(f"""
    <body name="obj_{obj['name']}" pos="{obj['x']} {obj['y']} {z0}">
      <freejoint name="joint_obj_{obj['name']}"/>
      <inertial pos="0 0 0" mass="0.035" diaginertia="2.5e-5 2.5e-5 2.5e-5"/>
      {geoms_xml}
    </body>""")

        return f"""<mujoco model="z70_sim">
  <compiler meshdir="{self.mesh_dir}" angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual>
    <global offwidth="1600" offheight="1200"/>
    <map znear="0.001" zfar="5.0"/>
    <headlight ambient="0.80 0.80 0.80" diffuse="0.22 0.22 0.22" specular="0 0 0"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.88 0.90 0.93" rgb2="0.74 0.78 0.84" width="128" height="128"/>
    <texture name="floor_tex" type="2d" file="{self.floor_tex_path}"/>
    <material name="floor_mat" texture="floor_tex" texrepeat="2 2" texuniform="true" reflectance="0" specular="0"/>
    <material name="wall_mat" rgba="0.86 0.86 0.84 1" reflectance="0" specular="0"/>
    <material name="body_mat" rgba="0.14 0.16 0.20 1" specular="0.20"/>
    <material name="dark_mat" rgba="0.10 0.11 0.14 1" specular="0.15"/>
    <mesh name="cad_body" file="cad_body.stl"/>
    <mesh name="cad_lid_base" file="cad_lid_base.stl"/>
    <mesh name="cad_lid" file="cad_lid.stl"/>
    <mesh name="cad_bumper_front" file="cad_bumper_front.stl"/>
    <mesh name="cad_bumper_rear" file="cad_bumper_rear.stl"/>
    <mesh name="cad_wheels" file="cad_wheels.stl"/>
    <mesh name="cad_mops" file="cad_mops.stl"/>
    <mesh name="cad_spinners" file="cad_spinners.stl"/>
    <mesh name="cad_lenses" file="cad_lenses.stl"/>
    <mesh name="cad_shoulder_mount" file="cad_shoulder_mount.stl"/>
    <mesh name="cad_link1" file="cad_link1_clearance.stl"/>
    <mesh name="cad_link2" file="cad_link2.stl"/>
    <mesh name="cad_hand" file="cad_hand_clearance.stl"/>
    <mesh name="cad_jaw_left" file="cad_jaw_left_clearance.stl"/>
    <mesh name="cad_jaw_right" file="cad_jaw_right_clearance.stl"/>
  </asset>
  <worldbody>
    <light pos="0 0 2.5" dir="0 0 -1" diffuse="0.22 0.22 0.22" directional="true" castshadow="false"/>
    <geom name="floor" type="plane" size="8 8 0.05" material="floor_mat" friction="1.0 0.01 0.002"/>
    <geom name="wall_n" type="box" pos="1.0 4.5 0.25" size="6.5 0.05 0.25" material="wall_mat"/>
    <geom name="wall_s" type="box" pos="1.0 -2.8 0.25" size="6.5 0.05 0.25" material="wall_mat"/>
    <geom name="wall_e" type="box" pos="7.2 0.8 0.25" size="0.05 4.0 0.25" material="wall_mat"/>
    <geom name="wall_w" type="box" pos="-4.8 0.8 0.25" size="0.05 4.0 0.25" material="wall_mat"/>

    <body name="base_footprint" pos="0 0 0">
      <inertial pos="0 0 0.045" mass="4.8" diaginertia="0.06 0.06 0.09"/>
      <joint name="base_x" type="slide" axis="1 0 0"/>
      <joint name="base_y" type="slide" axis="0 1 0"/>
      <joint name="base_yaw" type="hinge" axis="0 0 1"/>
      <geom name="chassis_visual" type="mesh" mesh="cad_body" material="body_mat" contype="0" conaffinity="0"/>
      <!-- CAD shell is open beneath the sliding cover. Visual only, inside the chassis. -->
      <geom name="bay_floor" type="cylinder" pos="0.096 0 0.014" size="0.161 0.001" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bay_left" type="box" pos="0.1 0.125 0.047" size="0.079 0.001 0.033" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bay_right" type="box" pos="0.1 -0.125 0.047" size="0.079 0.001 0.033" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bay_rear" type="box" pos="0.022 0 0.047" size="0.001 0.125 0.033" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bay_front" type="box" pos="0.184 0 0.047" size="0.001 0.125 0.033" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="rim_front" type="box" pos="0.1765 0 0.0835" size="0.002 0.121 0.0135" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="rim_rear" type="box" pos="0.116 0 0.0835" size="0.0015 0.121 0.0135" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="rim_left" type="box" pos="0.145 0.122 0.085" size="0.033 0.0015 0.015" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="rim_right" type="box" pos="0.145 -0.122 0.085" size="0.033 0.0015 0.015" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bumper_visual" type="mesh" mesh="cad_bumper_front" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="bumper_rear_visual" type="mesh" mesh="cad_bumper_rear" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="wheels_visual" type="mesh" mesh="cad_wheels" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="mops_visual" type="mesh" mesh="cad_mops" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="spinners_visual" type="mesh" mesh="cad_spinners" material="dark_mat" contype="0" conaffinity="0"/>
      <geom name="lenses_visual" type="mesh" mesh="cad_lenses" material="dark_mat" contype="0" conaffinity="0"/>
      <body name="arm_lid_base" pos="0 0 0">
        <geom name="lid_base_visual" type="mesh" mesh="cad_lid_base" material="dark_mat" contype="0" conaffinity="0"/>
        <body name="arm_compartment_lid" pos="0.0348 0 0.0986">
          <joint name="arm_lid" type="slide" axis="1 0 0"/>
          <geom name="lid_visual" type="mesh" mesh="cad_lid" material="dark_mat" contype="0" conaffinity="0"/>
        </body>
      </body>

      <camera name="front" pos="{self.cal['front_camera_x_m']} 0 {cam.h / 1000.0}" xyaxes="{front_xy}"
              resolution="1600 1200" sensorsize="1.6 1.2" focalpixel="{cam.f} {cam.f}"
              principalpixel="{800.0 - cam.cx} {600.0 - cam.cy}"/>

      <body name="arm_vendor_frame" pos="{vendor_pos}" xyaxes="{vendor_xy}">
        <body name="arm_shoulder_link" pos="{sh_pos}">
          <joint name="shoulder_slide_x" type="slide" axis="1 0 0"/>
          <joint name="shoulder_slide_y" type="slide" axis="0 1 0"/>
          <joint name="shoulder_roll" type="hinge" axis="1 0 0" pos="0 0 -0.070"/>
          <joint name="shoulder_yaw" type="hinge" axis="0 0 1"/>
          <geom name="shoulder_mount_visual" type="mesh" mesh="cad_shoulder_mount" material="dark_mat" contype="0" conaffinity="0"/>
          <body name="arm_link1" pos="0 0 0" xyaxes="{m3_xy}">
            <inertial pos="{l1 / 2} 0 0" mass="0.18" diaginertia="0.0005 0.0005 0.0002"/>
            <joint name="m3_joint" type="hinge" axis="0 1 0"/>
            <geom name="link1_visual" type="mesh" mesh="cad_link1" material="dark_mat" contype="0" conaffinity="0"/>
            <body name="arm_link2" pos="{l1} 0 0" xyaxes="{m4_xy}">
              <inertial pos="{l2 / 2} 0 0" mass="0.14" diaginertia="0.0003 0.0003 0.0001"/>
              <joint name="m4_joint" type="hinge" axis="0 1 0"/>
              <geom name="link2_visual" type="mesh" mesh="cad_link2" material="dark_mat" contype="0" conaffinity="0"/>
              <body name="arm_wrist_link" pos="{l2} 0 0">
                <inertial pos="0.02 0 0" mass="0.10" diaginertia="0.0001 0.0001 0.0001"/>
                <joint name="m5_joint" type="hinge" axis="-1 0 0"/>
                <geom name="hand_visual" type="mesh" mesh="cad_hand" material="dark_mat" group="1" contype="0" conaffinity="0"/>
                <camera name="gripper" pos="{grip_pos}" xyaxes="{grip_xy}"
                        resolution="1600 896" sensorsize="1.6 0.896" focalpixel="{fx_g} {fy_g}"
                        principalpixel="{800.0 - cx_g} {448.0 - cy_g}"/>
                <body name="jaw_left" pos="0.0515 0.0106 0.0041">
                  <inertial pos="0.015 0 0" mass="0.015" diaginertia="1e-5 1e-5 1e-5"/>
                  <joint name="jaw_left_joint" type="hinge" axis="0 0 1"/>
                  <geom name="jaw_left_visual" type="mesh" mesh="cad_jaw_left" material="dark_mat" group="1" contype="0" conaffinity="0"/>
                </body>
                <body name="jaw_right" pos="0.0515 -0.0101 0.0041">
                  <inertial pos="0.015 0 0" mass="0.015" diaginertia="1e-5 1e-5 1e-5"/>
                  <joint name="jaw_right_joint" type="hinge" axis="0 0 -1"/>
                  <geom name="jaw_right_visual" type="mesh" mesh="cad_jaw_right" material="dark_mat" group="1" contype="0" conaffinity="0"/>
                </body>
                <body name="pincher_marker_68" pos="{M_pos}" xyaxes="{M_xy}">
                  <geom name="m68_border" type="box" pos="0 0 -0.00003" size="0.010 0.010 0.00001" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_black" type="box" pos="0 0 -0.000015" size="0.0075 0.0075 0.000005" rgba="0.02 0.02 0.02 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b0" type="box" pos="-0.00375 0.00375 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b1" type="box" pos="-0.00125 0.00125 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b2" type="box" pos="0.00375 0.00125 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b3" type="box" pos="-0.00375 -0.00125 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b4" type="box" pos="0.00375 -0.00125 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b5" type="box" pos="-0.00375 -0.00375 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                  <geom name="m68_b6" type="box" pos="-0.00125 -0.00375 0.0" size="0.00125 0.00125 0.000005" rgba="1 1 1 1" group="2" contype="0" conaffinity="0"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
    {''.join(object_bodies)}
  </worldbody>
</mujoco>"""

    def reset(self) -> None:
        with self.lock:
            mujoco.mj_resetData(self.model, self.data)
            if self.pickup:
                self.pickup.reset()
            self.robot_state = 3
            self.error_code = 0
            self.battery = 100
            self.in_cleaning = 0
            self.in_returning = 0
            self.deployed = False
            self.deploy_phase = 0.0
            self._deploy_started = None
            self.last_arm_result = 'reset'
            self.last_grasp = {}
            self.rc_active = False
            self.grab_mode = 0
            self.gripped_object = None
            self.gripped_local_offset = np.zeros(3)
            self.camera = 'front'
            self.preview_client = 'none'
            self.preview_status = 0
            self.joints = dict(POSES['IN_ROBOT'])
            self.pose = [0.0, 0.0, 0.0]
            for obj in self.objects_spec:
                self._set_object_pose(
                    obj['name'],
                    [obj['x'], obj['y'], obj.get('z', self._object_half_z(obj))],
                    yaw=float(obj.get('yaw', 0.0)),
                )
            self._sync_kinematics()

    def _joint_qpos_adr(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_qposadr[jid])

    def _set_object_pose(self, name: str, xyz: list[float] | np.ndarray, yaw: float = 0.0) -> None:
        adr = self._joint_qpos_adr(f'joint_obj_{name}')
        self.data.qpos[adr : adr + 3] = xyz
        self.data.qpos[adr + 3 : adr + 7] = [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]
        vadr = int(self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f'joint_obj_{name}')])
        self.data.qvel[vadr : vadr + 6] = 0.0

    def _get_object_pos(self, name: str) -> np.ndarray:
        adr = self._joint_qpos_adr(f'joint_obj_{name}')
        return self.data.qpos[adr : adr + 3].copy()

    def _active_joints(self) -> tuple[float, float, float, float]:
        if not self.deployed or self.joints['m3'] < LIMITS['m3'][0]:
            return hand.deploy_pose(self.deploy_phase)[4:]
        return (self.joints['m3'], self.joints['m4'], self.joints['m5'], self.joints['m6'])

    def _world_hand_pose(self) -> np.ndarray:
        if not self.deployed:
            # The fixed-pedestal planner does not model the slide, roll or yaw.
            wrist = self.data.body('arm_wrist_link')
            pose = np.eye(4)
            pose[:3, :3] = wrist.xmat.reshape(3, 3)
            pose[:3, 3] = wrist.xpos
            return pose
        T_base_hand = hand.hand_pose(self._active_joints())
        # Apply the profile offset to the entire wrist frame, as in the MJCF.
        T_base_hand[1, 3] += self.jaw_lateral_offset_m
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        T_world_base = np.array(
            [
                [c, -s, 0.0, x],
                [s, c, 0.0, y],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        return T_world_base @ T_base_hand

    DEPLOY_KEYFRAMES = hand.DEPLOY_KEYFRAMES

    def set_deploy_phase(self, phase: float) -> dict[str, float]:
        """Seek manually without letting camera refreshes advance the clock."""
        with self.lock:
            self._deploy_started = None
            self._apply_phase(phase)
            self._sync_kinematics()
            lid, _, roll, yaw, *_ = hand.deploy_pose(self.deploy_phase)
            return dict(phase=self.deploy_phase, arm_lid=lid, shoulder_roll_deg=roll,
                        shoulder_yaw_deg=yaw, **self.joints)

    def _apply_phase(self, phase):
        self.deploy_phase = max(0., min(1., phase))
        self.deployed = self.deploy_phase == 1.
        angles = hand.deploy_pose(self.deploy_phase)[4:]
        self.joints = dict(zip(('m3', 'm4', 'm5', 'm6'), angles))
        if self.deployed:
            self._deploy_started = None

    def _deploy(self):
        if self._deploy_started is not None or self.deployed:
            return
        self.grab_mode = self.grab_mode or 1
        self.robot_state = 39
        if self.realtime_deploy and not self.pickup:
            self._deploy_started = time.monotonic()
            self._apply_phase(0.)
        else:
            if self.pickup:
                for t in np.linspace(0., 1., 241):
                    self._apply_phase(float(t))
                    self._sync_kinematics()
                    self.pickup.data.qpos[:] = self.data.qpos
                    mujoco.mj_fwdPosition(self.model, self.pickup.data)
                    reason, margin = self.pickup.clearance()
                    if reason:
                        self._apply_phase(max(0., float(t) - 1/240))
                        self.last_arm_result = self.pickup.reject('deployment_' + reason)
                        return
                    self.pickup.record('deploy', margin)
            if self.realtime_deploy:
                self._apply_phase(0.)
                self._deploy_started = time.monotonic()
            else:
                self._apply_phase(1.)

    def _stow(self):
        self._deploy_started = None
        self.deploy_phase = 0.
        self.deployed = False
        self.gripped_object = None
        if self.pickup:
            self.pickup.reset()
        self.joints = dict(POSES['IN_ROBOT'])

    def _advance_deploy(self):
        if self._deploy_started is not None:
            self._apply_phase((time.monotonic() - self._deploy_started) / hand.DEPLOY_SECONDS)
            self._sync_kinematics()

    def _sync_kinematics(self) -> None:
        self.data.qpos[self._joint_qpos_adr('base_x')] = self.pose[0]
        self.data.qpos[self._joint_qpos_adr('base_y')] = self.pose[1]
        self.data.qpos[self._joint_qpos_adr('base_yaw')] = self.pose[2]
        lid, slide, roll, yaw, *_ = hand.deploy_pose(1. if self.deployed else self.deploy_phase)
        self.data.qpos[self._joint_qpos_adr('arm_lid')] = lid
        # The parity profile's working wrist offset must not translate the stow bay.
        if not self.deployed:
            slide -= self.jaw_lateral_offset_m * min(1., max(0., (.66 - self.deploy_phase) / .22))
        self.data.qpos[self._joint_qpos_adr('shoulder_slide_x')] = hand.turret_clearance(yaw)
        self.data.qpos[self._joint_qpos_adr('shoulder_slide_y')] = slide
        self.data.qpos[self._joint_qpos_adr('shoulder_roll')] = math.radians(roll)
        self.data.qpos[self._joint_qpos_adr('shoulder_yaw')] = math.radians(yaw)
        q = app_to_urdf(*self._active_joints())
        self.data.qpos[self._joint_qpos_adr('m3_joint')] = q['m3_joint']
        self.data.qpos[self._joint_qpos_adr('m4_joint')] = q['m4_joint']
        self.data.qpos[self._joint_qpos_adr('m5_joint')] = q['m5_joint']
        opening = float(self.hand_cfg['opening_ratio']) * 2.0
        self.data.qpos[self._joint_qpos_adr('jaw_left_joint')] = q['m6_left_joint'] * opening
        self.data.qpos[self._joint_qpos_adr('jaw_right_joint')] = q['m6_right_joint'] * opening

        if self.gripped_object is not None:
            T_wh = self._world_hand_pose()
            if self.pickup and self.pickup.relative is not None:
                self.pickup.carried_pose(self.gripped_object, self.data.qpos, T_wh)
                mujoco.mj_forward(self.model, self.data)
                return
            world_pt = T_wh[:3, :3] @ self.gripped_local_offset + T_wh[:3, 3]
            world_pt[2] = max(self._object_half_z(self.gripped_object), float(world_pt[2]))
            obj_yaw = float(self.pose[2]) + float(getattr(self, 'gripped_rel_yaw', 0.0))
            self._set_object_pose(self.gripped_object, world_pt, yaw=obj_yaw)

        mujoco.mj_forward(self.model, self.data)

    def common_status(self) -> int:
        action_bits = 3 if self.deployed else int(self._deploy_started is not None or self.deploy_phase > 0)
        mode_bits = self.grab_mode & 0x3
        return (50178 & ~0xFC0) | (action_bits << 6) | (mode_bits << 10)

    def status_dict(self) -> dict[str, Any]:
        with self.lock:
            self._advance_deploy()
            cs = self.common_status()
            return dict(
                state=self.robot_state,
                error_code=self.error_code,
                battery=self.battery,
                common_status=cs,
                grab_status=(cs >> 6) & 0xF,
                in_cleaning=bool(self.in_cleaning),
                in_returning=bool(self.in_returning),
            )

    def camera_status_int(self) -> int:
        with self.lock:
            return 44453 if self.camera == 'gripper' else 11685

    def _render_on_thread(self, camera: str | None = None, *, pinch=False) -> tuple[bytes, str, int, int]:
        with self.lock:
            if self.sim_profile in ('sim_z70', 'sim_stress'):
                if time.monotonic() - self._camera_switched_at < self.switch_blackout_s:
                    raise RuntimeError('CAMERA_SWITCH_BLACKOUT')
                active = self.camera
            else:
                active = camera or self.camera
            if self._deploy_started is None:
                self._sync_kinematics()
            else:
                self._advance_deploy()
            if active == 'front':
                if self._renderer_front is None:
                    self._renderer_front = mujoco.Renderer(self.model, height=1200, width=1600)
                renderer, maps, w, h = self._renderer_front, self.front_maps, 1600, 1200
            else:
                if self._renderer_gripper is None:
                    self._renderer_gripper = mujoco.Renderer(self.model, height=896, width=1600)
                renderer, maps, w, h = self._renderer_gripper, self.gripper_maps, 1600, 896
            assert renderer is not None
            frame = self.data
            if pinch:
                # Replay the verified last closure sample, leaving the live lift intact.
                if not self.pickup or not self.gripped_object or not self.pickup.path:
                    raise RuntimeError('No confirmed pinch')
                frame = mujoco.MjData(self.model)
                frame.qpos[:] = self.pickup.path[-1]
                mujoco.mj_fwdPosition(self.model, frame)
            renderer.update_scene(frame, camera=active, scene_option=self.scn_option)
            bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            distorted = cv2.remap(bgr, maps[0], maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            ok, buf = cv2.imencode('.jpg', distorted, [cv2.IMWRITE_JPEG_QUALITY, 94])
            if not ok:
                raise RuntimeError('Failed to encode simulated JPEG frame')
            return buf.tobytes(), active, w, h

    def pinch_jpeg(self) -> bytes:
        return self._render_pool.submit(self._render_on_thread, pinch=True).result()[0]

    def render_jpeg(self, camera: str | None = None) -> tuple[bytes, str, int, int]:
        return self._render_pool.submit(self._render_on_thread, camera).result()

    def close(self) -> None:
        def _close_gl() -> None:
            for r in (self._renderer_front, self._renderer_gripper):
                if r is not None:
                    try:
                        r.close()
                    except Exception:
                        pass
            self._renderer_front = self._renderer_gripper = None
        try:
            self._render_pool.submit(_close_gl).result(timeout=2.0)
        except Exception:
            pass
        self._render_pool.shutdown(wait=False)

    def _apply_arm_target(self, candidate):
        """Keep RPC acknowledgement separate from the simulated joint estimate."""
        if not self.deployed:
            self.last_arm_result = 'stowed'
        elif self.enforce_rc_arm_exclusion and self.rc_active:
            self.last_arm_result = 'rc_active'
        elif candidate is None:
            self.last_arm_result = 'unreachable'
        elif candidate == self.joints:
            self.last_arm_result = 'no_change'
        else:
            x, y = vendor_forward(candidate['m3'], candidate['m4'])[1]
            old_x = vendor_forward(self.joints['m3'], self.joints['m4'])[1][0]
            fault = vendor_check(candidate['m3'], candidate['m4'], candidate['m5'])
            if fault == 'FAULT_GROUND_COLLISION' and y >= 0.0:
                fault = 'SUCCESS'
            if x > REACH_LIMIT_M and x > old_x:
                self.last_arm_result = 'reach_limit'
            elif self.sim_profile != 'sim_oracle' and fault != 'SUCCESS':
                self.last_arm_result = fault
            elif self.pickup and (blocked := self.pickup.sweep(self, target=candidate)):
                self.last_arm_result = blocked
            elif self.step_loss_prob and self._rng.random() < self.step_loss_prob:
                self.last_arm_result = 'step_loss'
            else:
                self.joints.update(candidate)
                self.last_arm_result = 'applied'
        return self.last_arm_result == 'applied'

    def _joint_step(self, selectors):
        candidate = dict(self.joints)
        for key, sel in zip(('m3', 'm4', 'm5'), selectors):
            direction = 1 if sel == 1 else -1 if sel == 2 else 0
            if direction:
                lo, hi = LIMITS[key]
                candidate[key] = max(lo, min(hi, candidate[key] + direction * JOINT_STEP_DEG))
        return self._apply_arm_target(candidate)

    def _direction_step(self, direction):
        dx, dy = {1: (0, 1), 2: (0, -1), 3: (1, 0), 4: (-1, 0)}[direction]
        current = (self.joints['m3'], self.joints['m4'])
        x, y = vendor_forward(*current)[1]
        sol = vendor_inverse(x + dx * HAND_STEP_M, y + dy * HAND_STEP_M, current)
        if sol is None or vendor_check(*sol, self.joints['m5']) != 'SUCCESS':
            return self._apply_arm_target(None)
        return self._apply_arm_target(dict(self.joints, m3=sol[0], m4=sol[1]))

    def handle_rpc(self, method: str, params: Any) -> tuple[str, Any]:
        """Execute a Roborock vendor RPC against the simulated state and physics.

        Returns ('ok', result) or ('timeout', None) or ('vendor_error', code).
        """
        with self.lock:
            if method != 'get_status':
                self._advance_deploy()
            p = params[0] if isinstance(params, list) and len(params) == 1 else params
            if method == 'get_status':
                return 'ok', [self.status_dict()]
            if method == 'get_camera_status':
                return 'ok', [self.camera_status_int()]
            if method == 'get_room_mapping':
                if self.map_preset == 'apartment':
                    return 'ok', [[r['segment_id'], str(r['id'])] for r in APARTMENT_ROOMS]
                return 'ok', [[1, 10], [2, 11]]
            if method == 'get_homesec_connect_status':
                return 'ok', [dict(status=self.preview_status, client_id=self.preview_client)]
            if method == 'stop_camera_preview':
                self.preview_status = 0
                self.preview_client = 'none'
                return 'ok', ['ok']
            if method == 'app_pick_up_enter_exit':
                if isinstance(p, dict) and isinstance(p.get('flag'), int) and p['flag'] in (0, 1, 2):
                    self.grab_mode = p['flag']
                    self.robot_state = 39 if self.grab_mode in (1, 2) else 3
                    return 'ok', ['ok']
                return 'vendor_error', -10007
            if method == 'app_arm_out_compartment':
                self._deploy()
                self._sync_kinematics()
                return 'ok', ['ok']
            if method in ('app_arm_in_compartment', 'app_arm_recover'):
                self._stow()
                if method == 'app_arm_in_compartment':
                    self.robot_state = 3
                self._sync_kinematics()
                return 'ok', ['ok']
            if method in ('app_open_gripper', 'app_put_down'):
                self.joints['m6'] = 90.0
                self._release_object()
                if method == 'app_put_down' and self.grab_mode == 2:
                    self.joints = dict(POSES['WORKING_POS'])
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_grip':
                if self.enforce_rc_arm_exclusion and self.rc_active:
                    return 'ok', ['ok']
                if self.gripped_object is not None:
                    return 'ok', ['ok']
                self._try_grasp_nearest()
                if self.pickup and (self.pickup.relative is not None or self.gripped_object is None):
                    # A rejected pinch never teleports the empty arm to transfer.
                    self._sync_kinematics()
                    return 'ok', ['ok']
                if self.grab_mode == 2:
                    self.joints = dict(POSES['TRANSFER_POS'])
                self.joints['m6'] = self.last_grasp.get(self.gripped_object, {}).get('opening_deg', 0.)
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_arm_move':
                if not isinstance(p, dict) or not isinstance(p.get('m'), list) or len(p['m']) not in (3, 5):
                    return 'vendor_error', -10007
                if self.inject_latency:
                    time.sleep(float(self._rng.uniform(0.016, 0.059)))
                self._joint_step(p['m'][:3])
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_arm_direction_move':
                if not isinstance(p, dict) or p.get('direction') not in (1, 2, 3, 4):
                    return 'vendor_error', -10007
                self._direction_step(p['direction'])
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_start_program':
                if not isinstance(p, dict) or not isinstance(p.get('cmd_ids'), list):
                    return 'vendor_error', -10007
                for c in p['cmd_ids']:
                    if not isinstance(c, dict):
                        continue
                    cmd = c.get('cmd_id')
                    n = int(c.get('step', 1)) if isinstance(c.get('step'), int) and c.get('step', 1) > 0 else 1
                    if cmd == 'arm_in':
                        self._stow()
                        self.robot_state = 3
                    elif cmd == 'arm_out':
                        self._deploy()
                    elif cmd == 'arm_joints' and isinstance(c.get('value'), list):
                        for _ in range(n):
                            if not self._joint_step(c['value'][:3]):
                                break
                        if (self.last_arm_result in ('applied', 'no_change')
                                and len(c['value']) >= 4 and c['value'][3] in (1, 2)):
                            opening = 90.0 if c['value'][3] == 1 else 0.0
                            if self.pickup:
                                self._sync_kinematics()
                                self._apply_arm_target(dict(self.joints, m6=opening))
                            else:
                                self.joints['m6'] = opening
                    elif cmd == 'arm_move' and c.get('direction') in (1, 2, 3, 4):
                        for _ in range(n):
                            if not self._direction_step(c['direction']):
                                break
                self._sync_kinematics()
                return 'ok', ['ok']
            if method in ('app_rc_start', 'app_rc_stop', 'app_rc_end', 'app_stop_grasp', 'app_stop', 'stop_goto_target'):
                if method == 'app_rc_start':
                    self.rc_active = True
                elif method in ('app_rc_end', 'app_stop', 'app_stop_grasp'):
                    self.rc_active = False
                if method == 'stop_goto_target':
                    self.robot_state = 3
                return 'ok', ['ok']
            if method == 'app_rc_move':
                if not isinstance(params, list) or len(params) != 1 or not isinstance(params[0], dict):
                    return 'vendor_error', -10007
                cmd = params[0]
                vel = float(cmd.get('velocity', 0.0))
                omega = float(cmd.get('omega', 0.0))
                dur_s = float(cmd.get('duration', 0.0)) / 1000.0
                yaw_gain = 0.70 if omega >= 0 else 0.65
                fwd_gain = 0.65
                dtheta = omega * yaw_gain * dur_s
                dist = vel * fwd_gain * dur_s
                mid_yaw = self.pose[2] + dtheta * 0.5
                if self.pickup and self.deployed:
                    goal = [self.pose[0] + dist*math.cos(mid_yaw),
                            self.pose[1] + dist*math.sin(mid_yaw), self.pose[2]+dtheta]
                    if self.pickup.sweep(self, base=goal):
                        return 'vendor_error', -10007
                self.pose[0] += dist * math.cos(mid_yaw)
                self.pose[1] += dist * math.sin(mid_yaw)
                self.pose[2] = math.atan2(math.sin(self.pose[2] + dtheta), math.cos(self.pose[2] + dtheta))
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_goto_target':
                if not isinstance(params, list) or len(params) != 2:
                    return 'vendor_error', -10007
                tx_m, ty_m = float(params[0]) / 1000.0, float(params[1]) / 1000.0
                dx, dy = tx_m - self.pose[0], ty_m - self.pose[1]
                if math.hypot(dx, dy) > 1e-4:
                    self.pose[2] = math.atan2(dy, dx)
                self.pose[0], self.pose[1] = tx_m, ty_m
                self.robot_state = 3
                self.map_sequence += 1
                self.map_saved_at = int(time.time() * 1000)
                self._sync_kinematics()
                return 'ok', ['ok']
            if method == 'app_change_camera':
                flag = p.get('flag') if isinstance(p, dict) else None
                if flag not in (0, 1):
                    return 'vendor_error', -10007
                if flag == 1 and (not self.deployed or self.grab_mode not in (1, 2)):
                    return 'vendor_error', -10002
                next_cam = 'gripper' if flag == 1 else 'front'
                if next_cam != self.camera:
                    self._camera_switched_at = time.monotonic()
                self.camera = next_cam
                # Firmware switches lens without sending an RPC reply (expected 500ms timeout)
                return 'timeout', None
            return 'ok', ['ok']

    def _jaw_world(self) -> np.ndarray:
        """World-frame jaw center, incorporating measured sim_z70 lateral mount offset."""
        T_wh = self._world_hand_pose()
        jaw = T_wh[:3, :3] @ hand.grasp_reference() + T_wh[:3, 3]
        return jaw

    def _jaw_pinch_alignment_deg(self, obj: dict[str, Any], T_wh: np.ndarray) -> float:
        """Angle (0..90 deg) between jaw closing axis and an object's narrow pinch axis in XY."""
        jaw_vec = T_wh[:3, :3] @ np.array([0.0, 1.0, 0.0])
        jaw_xy = jaw_vec[:2]
        n_j = float(np.linalg.norm(jaw_xy))
        if n_j < 1e-6:
            return 0.0
        jaw_xy = jaw_xy / n_j
        adr = self._joint_qpos_adr(f"joint_obj_{obj['name']}")
        qw, qx, qy, qz = self.data.qpos[adr + 3 : adr + 7]
        obj_yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        sx, sy = (obj.get('size') or (0.03, 0.03, 0.01))[:2]
        # Narrow pinch axis is X when sy >= sx (elongated along Y), else Y.
        pinch_yaw = obj_yaw if sy >= sx else obj_yaw + math.pi * 0.5
        pinch_xy = np.array([math.cos(pinch_yaw), math.sin(pinch_yaw)])
        cos_a = min(1.0, abs(float(np.dot(jaw_xy, pinch_xy))))
        return math.degrees(math.acos(cos_a))

    def _pinch_contact(self, name):
        """Sweep the actual jaw meshes against one fixed collision solid.

        A geometric prerequisite only. No cloth deformation or friction model.
        Use a private state so queries cannot move the arm or the scene.
        """
        if self.pickup and any(o['name'] == name and soft_shape(o) for o in self.objects_spec):
            return self.pickup.pinch(self, name)
        scratch = mujoco.MjData(self.model)
        scratch.qpos[:] = self.data.qpos
        target = self.model.geom(f'geom_obj_{name}').id
        jaws = [self.model.geom(f'jaw_{side}_visual').id for side in ('left', 'right')]
        indices = [self._joint_qpos_adr(f'jaw_{side}_joint') for side in ('left', 'right')]
        obj_spec = next((o for o in self.objects_spec if o['name'] == name), {})
        is_cloth = obj_spec.get('shape') == 'cloth'
        opening = self._active_joints()[3]
        best_gap = math.inf
        for deg in np.linspace(opening, 0, math.ceil(opening) + 1):
            scratch.qpos[indices] = math.radians(deg) * self.hand_cfg['opening_ratio']
            mujoco.mj_fwdPosition(self.model, scratch)
            gap = max(mujoco.mj_geomDistance(self.model, scratch, jaw, target, 1., None)
                      for jaw in jaws)
            best_gap = min(best_gap, gap)
            if deg == opening and gap <= 0:
                if is_cloth and gap > -0.022:
                    self.last_grasp[name] = dict(contact=True, opening_deg=float(deg), gap_m=gap)
                    return True
                self.last_grasp[name] = dict(contact=False, reason='initial_overlap', gap_m=gap)
                return False
            if gap <= 0:
                self.last_grasp[name] = dict(contact=True, opening_deg=float(deg), gap_m=gap)
                return True
        self.last_grasp[name] = dict(contact=False, gap_m=best_gap)
        return False

    def _try_grasp_nearest(self) -> None:
        self.last_grasp = {}
        if not self.deployed or self.gripped_object is not None:
            return
        if self.sim_profile != 'sim_oracle' and self.joints['m6'] <= 0:
            return
        T_wh = self._world_hand_pose()
        jaw_world = self._jaw_world()
        best_name = None
        best_dist = 0.085
        for obj in self.objects_spec:
            pos = self._get_object_pos(obj['name'])
            dist = float(np.linalg.norm(pos - jaw_world))
            if dist < best_dist:
                if obj.get('require_m5_align', False):
                    err_deg = self._jaw_pinch_alignment_deg(obj, T_wh)
                    if err_deg > float(obj.get('m5_align_tol_deg', 28.0)):
                        self.last_grasp[obj['name']] = dict(contact=False, reason='angle')
                        continue
                    sz = float((obj.get('size') or (0.03, 0.03, 0.01))[2])
                    if obj.get('shape') != 'cloth' and abs(float(jaw_world[2]) - float(pos[2])) > max(0.022, sz * 1.6):
                        continue
                if self.sim_profile != 'sim_oracle' and not self._pinch_contact(obj['name']):
                    continue
                best_dist = dist
                best_name = obj['name']
        if best_name is not None:
            if self.pickup and any(o['name'] == best_name and soft_shape(o) for o in self.objects_spec):
                if len(self.objects_spec) == 1 or self.pickup.pinch(self, best_name):
                    self.pickup.transfer(self, best_name)
                return
            self.gripped_object = best_name
            pos = self._get_object_pos(best_name)
            self.gripped_local_offset = T_wh[:3, :3].T @ (pos - T_wh[:3, 3])
            adr = self._joint_qpos_adr(f'joint_obj_{best_name}')
            qw, qx, qy, qz = self.data.qpos[adr + 3 : adr + 7]
            cur_yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            self.gripped_rel_yaw = cur_yaw - float(self.pose[2])

    def _object_half_z(self, target: str | dict[str, Any]) -> float:
        spec = target if isinstance(target, dict) else next((o for o in self.objects_spec if o['name'] == target), None)
        return float(spec['size'][2]) if spec and spec.get('shape') in ('box', 'cloth') else OBJECT_SIZE_M / 2

    def _release_object(self) -> None:
        if self.gripped_object is None:
            return
        name = self.gripped_object
        pos = self._get_object_pos(name)
        self.gripped_object = None
        if self.pickup:
            self.pickup.reset()
        half_z = self._object_half_z(name)
        # Settle onto floor or onto a supporting object directly below
        support_z = 0.0
        for other in self.objects_spec:
            if other['name'] == name:
                continue
            opos = self._get_object_pos(other['name'])
            if math.hypot(float(pos[0] - opos[0]), float(pos[1] - opos[1])) < OBJECT_SIZE_M * 0.75:
                if opos[2] < pos[2]:
                    support_z = max(support_z, float(opos[2]) + self._object_half_z(other))
        pos[2] = support_z + half_z
        obj_yaw = float(self.pose[2]) + float(getattr(self, 'gripped_rel_yaw', 0.0))
        self._set_object_pose(name, pos, yaw=obj_yaw)
        for _ in range(25):
            mujoco.mj_step(self.model, self.data)

    def home_rooms(self) -> list[dict[str, Any]]:
        if self.map_preset == 'apartment':
            return [dict(id=r['id'], name=r['name']) for r in APARTMENT_ROOMS]
        return [dict(id=10, name='Living Room'), dict(id=11, name='Study')]

    def raw_map(self, refresh: bool = False) -> tuple[bytes, int, int]:
        with self.lock:
            if refresh:
                self.map_sequence += 1
                self.map_saved_at = int(time.time() * 1000)
            raw = encode_v1_map(
                robot_pose=(self.pose[0], self.pose[1], self.pose[2]),
                dock_pose=self.dock,
                preset=self.map_preset,
            )
            return raw, self.map_sequence, self.map_saved_at


def ensure_token_file(path: str | Path) -> str:
    p = Path(path)
    if p.is_file():
        return p.read_text().strip()
    p.parent.mkdir(parents=True, exist_ok=True)
    token = secrets.token_urlsafe(32)
    p.write_text(token)
    p.chmod(0o600)
    return token


def _pulse_params(method: str, params: Any) -> dict[str, float] | None:
    if method != 'app_rc_move' or not isinstance(params, list) or len(params) != 1:
        return None
    p = params[0]
    if not isinstance(p, dict):
        return None
    try:
        vel = float(p['velocity'])
        omega = float(p['omega'])
        dur = float(p['duration'])
    except (KeyError, TypeError, ValueError):
        return None
    if not all(abs(x) <= 10.0 for x in (vel, omega)) or not (0.0 < dur <= 120000.0):
        return None
    return dict(velocity=vel, omega=omega, duration=dur)


class SimServer:
    """Thread-safe HTTP server implementing the z70_driver private transport and optional /api/ros/* proxy."""

    def __init__(
        self,
        world: SimWorld | None = None,
        host: str = '127.0.0.1',
        port: int = 0,
        token: str = '',
        ros_gateway_origin: str = '',
    ):
        self.world = world or SimWorld(realtime_deploy=True)
        self.host = host
        self.requested_port = port
        self.token = token
        self.ros_gateway_origin = ros_gateway_origin.rstrip('/')
        self.observation_session = str(uuid.uuid4())
        self.events_session = str(uuid.uuid4())
        self.event_sequence = 0
        self.event_lock = threading.Lock()
        self.event_clients: list[queue.Queue[bytes | None]] = []
        self.session_enabled = True
        self.stop_event = threading.Event()
        self.httpd = ThreadingHTTPServer((self.host, self.requested_port), self._make_handler())
        self.httpd.daemon_threads = True
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        return int(self.httpd.server_port)

    @property
    def origin(self) -> str:
        return f'http://{self.host}:{self.port}'

    def start(self) -> 'SimServer':
        if self._thread is None:
            self._thread = threading.Thread(target=self.httpd.serve_forever, name='z70_sim_http', daemon=True)
            self._thread.start()
        return self

    def stop(self) -> None:
        self.stop_event.set()
        with self.event_lock:
            for q in self.event_clients:
                try:
                    q.put_nowait(None)
                except queue.Full:
                    pass
            self.event_clients.clear()
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=5.0)
        self.world.close()

    def emit_event(
        self,
        *,
        command_id: str,
        attempt_id: str,
        attempt_index: int,
        phase: str,
        operation: str,
        requested_at: int,
        attempted_at: int | None,
        finished_at: int | None,
        dispatch: str,
        response: str,
        error_code: str = 'NONE',
        vendor_code: int | None = None,
        params: dict[str, float] | None = None,
    ) -> None:
        with self.event_lock:
            self.event_sequence += 1
            row: dict[str, Any] = dict(
                sessionId=self.events_session,
                sequence=self.event_sequence,
                commandId=command_id,
                attemptId=attempt_id,
                attemptIndex=attempt_index,
                phase=phase,
                operation=operation,
                requestedAt=requested_at,
                attemptedAt=attempted_at,
                finishedAt=finished_at,
                writeTimeKnown=False,
                dispatch=dispatch,
                response=response,
                errorCode=error_code,
            )
            if vendor_code is not None:
                row['vendorCode'] = vendor_code
            if params is not None:
                row['params'] = params
            line = json.dumps(row).encode('utf-8') + b'\n'
            for q in list(self.event_clients):
                try:
                    q.put_nowait(line)
                except queue.Full:
                    self.event_clients.remove(q)

    def dispatch_rpc(
        self,
        method: str,
        params: Any,
        command_id: str | None = None,
        transport: str = 'local',
    ) -> dict[str, Any]:
        cid = command_id or str(uuid.uuid4())
        aid = str(uuid.uuid4())
        started_at = int(time.time() * 1000)
        pp = _pulse_params(method, params)
        attempted_at: int | None = None
        finished_at: int | None = None

        def emit(phase: str, dispatch: str, response: str, error_code: str = 'NONE',
                 vendor_code: int | None = None, attempt: str = aid) -> None:
            self.emit_event(
                command_id=cid, attempt_id=attempt, attempt_index=0, phase=phase, operation=method,
                requested_at=started_at, attempted_at=attempted_at, finished_at=finished_at,
                dispatch=dispatch, response=response, error_code=error_code,
                vendor_code=vendor_code, params=pp,
            )

        emit('accepted', 'not_sent', 'none', attempt=cid)
        attempted_at = int(time.time() * 1000)
        emit('dispatched', 'unknown', 'none')

        kind, val = self.world.handle_rpc(method, params)
        finished_at = int(time.time() * 1000)
        base = dict(requestId=cid, commandId=cid, attemptId=aid, attemptIndex=0,
                    startedAt=started_at, finishedAt=finished_at, deviceId='sim-z70-duid', transport=transport)

        def finish(dispatch: str, response: str, error_code: str = 'NONE', vendor_code: int | None = None) -> None:
            for phase in ('replied', 'finished'):
                emit(phase, dispatch, response, error_code, vendor_code)

        if kind == 'ok':
            finish('sent', 'received')
            return dict(base, dispatch='sent', response='received', result=val)

        if kind == 'vendor_error':
            vcode = int(val) if isinstance(val, int) else -10007
            finish('sent', 'vendor_error', 'VENDOR_REJECTED', vcode)
            return dict(base, dispatch='sent', response='vendor_error', vendorCode=vcode, error='Robot rejected RPC')

        finish('unknown', 'transport_error', 'TIMEOUT')
        return dict(base, dispatch='unknown', response='transport_error',
                    transportReason='timeout', error='Device transport failed')

    def _make_handler(self):
        sim = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                pass

            def _check_auth(self) -> bool:
                if not sim.token:
                    return True
                if hmac.compare_digest(self.headers.get('Authorization', ''), f'Bearer {sim.token}'):
                    return True
                self._json(403, {'error': 'Private driver bearer authentication required.', 'dispatch': 'not_sent'})
                return False

            def _send(self, status: int, content_type: str, payload: bytes, headers: dict[str, Any] | None = None) -> None:
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(payload)))
                for k, v in (headers or {}).items():
                    self.send_header(k, str(v))
                self.end_headers()
                self.wfile.write(payload)

            def _json(self, status: int, body: Any, headers: dict[str, Any] | None = None) -> None:
                self._send(status, 'application/json; charset=utf-8', json.dumps(body).encode('utf-8'), headers)

            def _read_json(self) -> dict[str, Any]:
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length) if length > 0 else b'{}'
                return json.loads(raw.decode('utf-8'))

            def _proxy_ros(self, method: str) -> None:
                if not sim.ros_gateway_origin:
                    self._json(503, {'error': 'ROS_UNAVAILABLE', 'dispatch': 'not_sent'})
                    return
                length = int(self.headers.get('Content-Length', '0'))
                data = self.rfile.read(length) if length > 0 else None
                headers = {'Accept': 'application/json'}
                if data is not None:
                    headers['Content-Type'] = 'application/json'
                if sim.token:
                    headers['Authorization'] = f'Bearer {sim.token}'
                req = urllib.request.Request(
                    sim.ros_gateway_origin + self.path,
                    data=data,
                    headers=headers,
                    method=method,
                )
                try:
                    with urllib.request.urlopen(req, timeout=35.0) as resp:
                        forwarded = {
                            k: v for k, v in resp.headers.items()
                            if k.lower() not in ('transfer-encoding', 'connection', 'content-length', 'content-type')
                        }
                        self._send(resp.status, resp.headers.get('Content-Type', 'application/json'), resp.read(), forwarded)
                except urllib.error.HTTPError as e:
                    self._send(e.code, e.headers.get('Content-Type', 'application/json'), e.read())
                except Exception:
                    self._json(503, {'error': 'ROS_UNAVAILABLE', 'dispatch': 'not_sent'})

            def do_GET(self) -> None:
                if self.path == '/healthz':
                    self._json(200, {'available': not sim.stop_event.is_set(), 'simulator': 'mujoco'})
                    return
                if self.path == '/api/session':
                    self._json(200, {'authenticated': True, 'scope': 'control', 'setupAvailable': False})
                    return
                if self.path == '/api/setup':
                    self._json(200, {
                        'device': {
                            'id': 'sim-z70-duid',
                            'name': 'Roborock Saros Z70 (MuJoCo Sim)',
                            'model': 'roborock.vacuum.a179',
                            'host': '127.0.0.1',
                            'localProtocol': 'L01',
                        },
                        'accountConfigured': True,
                        'pinConfigured': True,
                    })
                    return
                if not self.path.startswith('/api/'):
                    web_root = (Path(os.environ.get('Z70_REPO', '.')).resolve() / 'dist' / 'web').resolve()
                    rel = self.path.split('?', 1)[0].lstrip('/') or 'index.html'
                    target = (web_root / rel).resolve()
                    if not (target.is_relative_to(web_root) and target.is_file()):
                        target = web_root / 'index.html'
                    if target.is_file():
                        mime = {
                            '.html': 'text/html; charset=utf-8',
                            '.js': 'text/javascript; charset=utf-8',
                            '.css': 'text/css; charset=utf-8',
                            '.svg': 'image/svg+xml',
                            '.json': 'application/json; charset=utf-8',
                        }.get(target.suffix.lower(), 'application/octet-stream')
                        self._send(200, mime, target.read_bytes())
                        return
                if self.path.startswith('/api/ros/'):
                    self._proxy_ros('GET')
                    return
                if not self._check_auth():
                    return
                if self.path == '/api/commands/events':
                    q: queue.Queue[bytes | None] = queue.Queue(maxsize=256)
                    with sim.event_lock:
                        sim.event_clients.append(q)
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/x-ndjson')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    try:
                        while not sim.stop_event.is_set():
                            try:
                                item = q.get(timeout=0.4)
                                if item is None:
                                    break
                                self.wfile.write(item)
                                self.wfile.flush()
                            except queue.Empty:
                                self.wfile.write(b'\n')
                                self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        with sim.event_lock:
                            if q in sim.event_clients:
                                sim.event_clients.remove(q)
                    return

                if self.path == '/api/state':
                    now = int(time.time() * 1000)
                    status_val = sim.world.status_dict()
                    cam_val = sim.world.camera_status_int()
                    self._json(
                        200,
                        dict(
                            observationSession=sim.observation_session,
                            # Same-host simulator and display use the same monotonic clock.
                            simDeployStarted=sim.world._deploy_started,
                            device=dict(
                                id='sim-z70-duid',
                                name='Roborock Saros Z70 (MuJoCo Sim)',
                                model='roborock.vacuum.a179',
                                cloudProtocolVersion='L01',
                                localProtocol='L01',
                            ),
                            connection=dict(state='connected', protocol='L01', connectedAt=now),
                            telemetry=dict(
                                status=dict(value=status_val, observedAt=now, requestedAt=now, error=None),
                                camera=dict(value=[cam_val], observedAt=now, requestedAt=now, error=None),
                            ),
                            api=dict(
                                rpc=None,
                                commandOwner='ROS',
                                rosRawRpc='/z70/driver/raw_rpc',
                                genericVendorRpc=True,
                            ),
                            camera=dict(
                                configured=True,
                                pinCached=True,
                                feedLensVerified=True,
                                acquisition=dict(available=True, stage='connected', failure='none'),
                                streamDiagnostics=None,
                                sourceAudit=dict(available=True, matches=True),
                            ),
                        ),
                    )
                    return

                if self.path == '/api/home/rooms':
                    self._json(
                        200,
                        dict(
                            source='cached',
                            rooms=sim.world.home_rooms(),
                        ),
                    )
                    return

                if self.path == '/api/map/cache/raw':
                    raw, seq, saved_at = sim.world.raw_map(refresh=False)
                    self._send(
                        200,
                        'application/octet-stream',
                        raw,
                        {
                            'X-Roboclaw-Observation-Session': sim.observation_session,
                            'X-Map-Saved-At': saved_at,
                            'X-Map-Index': 0,
                            'X-Map-Sequence': seq,
                        },
                    )
                    return

                self._json(404, {'error': 'Not found.'})

            def do_DELETE(self) -> None:
                if self.path == '/api/session':
                    self._send(204, 'text/plain', b'')
                    return
                self._json(404, {'error': 'Not found.'})

            def do_POST(self) -> None:
                if self.path == '/api/session':
                    self._read_json()
                    self._json(200, {'authenticated': True, 'scope': 'control', 'setupAvailable': False})
                    return
                if self.path.startswith('/api/ros/'):
                    self._proxy_ros('POST')
                    return
                if not self._check_auth():
                    return
                body = self._read_json()

                if self.path == '/api/driver/control/session':
                    enabled = bool(body.get('enabled', True))
                    sim.session_enabled = enabled
                    if not enabled:
                        sim.world.preview_status = 0
                        sim.world.preview_client = 'none'
                    self._json(200, {'enabled': sim.session_enabled, 'streams_released': not sim.session_enabled})
                    return

                if self.path == '/api/driver/rpc':
                    method = str(body.get('method', ''))
                    params = body.get('params', [])
                    command_id = body.get('commandId')
                    transport = str(body.get('transport', 'local'))
                    outcome = sim.dispatch_rpc(method, params, command_id=command_id, transport=transport)
                    self._json(200 if outcome['response'] == 'received' else 502, outcome)
                    return

                if self.path == '/api/camera/frame':
                    if not sim.session_enabled:
                        self._json(409, {'error': 'SESSION_STOPPED', 'dispatch': 'not_sent'})
                        return
                    req_cam = body.get('camera')
                    if req_cam is not None and req_cam not in ('front', 'gripper'):
                        self._json(400, {'error': 'INVALID_INPUT', 'dispatch': 'not_sent'})
                        return
                    jpeg, active, w, h = sim.world.render_jpeg(req_cam)
                    self._send(
                        200,
                        'image/jpeg',
                        jpeg,
                        {
                            'X-Roboclaw-Frame-Id': uuid.uuid4(),
                            'X-Roboclaw-Camera-Session': sim.observation_session,
                            'X-Roboclaw-Received-At': int(time.time() * 1000),
                            'X-Roboclaw-Camera': active,
                            'X-Roboclaw-Size-Camera': active,
                            'X-Roboclaw-Image-Width': w,
                            'X-Roboclaw-Image-Height': h,
                        },
                    )
                    return

                if self.path == '/api/driver/camera/select':
                    target = body.get('camera')
                    if target not in ('front', 'gripper'):
                        self._json(400, {'error': 'Unknown camera name.', 'dispatch': 'not_sent'})
                        return
                    outcomes = []
                    if sim.world.camera != target:
                        flag = 1 if target == 'gripper' else 0
                        out = sim.dispatch_rpc('app_change_camera', {'flag': flag})
                        outcomes.append({'method': 'app_change_camera', 'outcome': out})
                        if out['response'] == 'vendor_error':
                            self._json(
                                409,
                                {
                                    'error': 'Robot refused camera selection; gripper needs pickup mode with arm out.',
                                    'dispatch': 'sent',
                                },
                            )
                            return
                    self._json(200, {'camera': sim.world.camera, 'outcomes': outcomes})
                    return

                if self.path == '/api/map/cache/refresh':
                    raw, seq, saved_at = sim.world.raw_map(refresh=True)
                    self._json(
                        200,
                        dict(cached=True, savedAt=saved_at, mapIndex=0, mapSequence=seq, bytes=len(raw)),
                    )
                    return

                self._json(404, {'error': 'Not found.'})

        return Handler


def create_sim_server(
    world: SimWorld | None = None,
    host: str = '127.0.0.1',
    port: int = 0,
    token: str = '',
) -> SimServer:
    return SimServer(world=world, host=host, port=port, token=token).start()


def main() -> None:
    parser = argparse.ArgumentParser(description='MuJoCo Roborock Z70 simulation transport sidecar.')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=57110)
    parser.add_argument('--token-file', default='')
    parser.add_argument('--ros-gateway-origin', default='')
    args = parser.parse_args()

    token = ensure_token_file(args.token_file) if args.token_file else ''

    server = SimServer(host=args.host, port=args.port, token=token, ros_gateway_origin=args.ros_gateway_origin)
    server.start()
    print(f'z70_sim MuJoCo sidecar listening on {server.origin}')
    try:
        while not server.stop_event.wait(1.0):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == '__main__':
    main()
