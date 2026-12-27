"""Camera-driven visual-servo pickup and LeRobot episode recorder for real Z70 bootstrap collection.

Uses live front-camera RGB perception (no empty-floor background subtraction, no MuJoCo at runtime),
bounded base pulses to align into hardware-verified floor grasp poses, collision-checked multi-axis
arm descent, deterministic post-grasp hold, and automatic `EpisodeRecorder` logging.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import time
from typing import Any, Callable

import cv2
import numpy as np
import requests

from z70_description import arm_model as hand
from z70_driver.recorder import EpisodeRecorder
from . import perception, planner

# Hardware-verified floor grasp poses from docs/z70-arm-model.md.
# Dodecahedron (66 mm tall) uses (250, 115) so the wrist housing clears the top face cleanly.
GRASP_PROFILES: dict[str, tuple[int, int]] = {
    'dodecahedron': (250, 115),
    'thick_cloth': (250, 105),
    'medium_cloth': (250, 95),
    'flat_cloth': (250, 85),
}

DEFAULT_DATASET_DIR = Path.home() / '.local/share/RRsZ70_ROS2/datasets/real_bootstrap'
OBJECT_SIZE_M = 0.066


def _axial_error(a: float, b: float) -> float:
    """Smallest angle in [0, pi/2] between two undirected axes."""
    return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


def solve_wrist_m5(m3: int, m4: int, cloth_yaw_rad: float) -> int:
    """Choose the 10-degree M5 angle whose jaw closing axis is perpendicular to `cloth_yaw_rad`."""
    desired_jaw_axis = cloth_yaw_rad + math.pi / 2.0
    best_m5 = 0
    best_err = math.inf
    for m5 in range(0, 151, 10):
        T = hand.hand_pose((m3, m4, m5, 90))
        jaw_axis = math.atan2(float(T[1, 1]), float(T[0, 1]))
        err = _axial_error(jaw_axis, desired_jaw_axis)
        if err < best_err:
            best_err = err
            best_m5 = m5
    return best_m5


def plan_firmware_trajectory(start: tuple[int, int, int], goal: tuple[int, int, int]) -> list[dict[str, Any]]:
    """Plan 10-degree multi-axis steps respecting CAD safety AND the 0.367 m Z70 firmware reach guard."""
    from collections import deque

    s2 = (int(start[0]), int(start[1]))
    g2 = (int(goal[0]), int(goal[1]))
    moves = (
        ((10, 10), [1, 1, 0]), ((-10, -10), [2, 2, 0]), ((10, -10), [1, 2, 0]), ((-10, 10), [2, 1, 0]),
        ((10, 0), [1, 0, 0]), ((-10, 0), [2, 0, 0]), ((0, 10), [0, 1, 0]), ((0, -10), [0, 2, 0]),
    )
    dir3 = 1 if g2[0] > s2[0] else (-1 if g2[0] < s2[0] else 0)
    dir4 = 1 if g2[1] > s2[1] else (-1 if g2[1] < s2[1] else 0)
    base_steps: list[dict[str, Any]] | None = None
    for monotonic in (True, False):
        queue = deque([s2])
        parent: dict[tuple[int, int], tuple[tuple[int, int], list[int]] | None] = {s2: None}
        while queue:
            st = queue.popleft()
            if st == g2:
                seq = []
                while (entry := parent[st]) is not None:
                    prev, codes = entry
                    seq.append({'m': codes, 'state': [st[0], st[1]]})
                    st = prev
                base_steps = seq[::-1]
                break
            for (d3, d4), codes in moves:
                if monotonic:
                    if (dir3 > 0 and d3 < 0) or (dir3 < 0 and d3 > 0) or (dir3 == 0 and d3 != 0):
                        continue
                    if (dir4 > 0 and d4 < 0) or (dir4 < 0 and d4 > 0) or (dir4 == 0 and d4 != 0):
                        continue
                nxt = (st[0] + d3, st[1] + d4)
                if nxt in parent:
                    continue
                if hand.vendor_forward(nxt[0], nxt[1])[1][0] > 0.367:
                    continue
                if not planner.safe((nxt[0], nxt[1], int(start[2]), 90)):
                    continue
                if not planner.safe_edge((st[0], st[1], int(start[2]), 90), (nxt[0], nxt[1], int(start[2]), 90)):
                    continue
                parent[nxt] = (st, list(codes))
                queue.append(nxt)
        if base_steps is not None:
            break
    if base_steps is None:
        raise ValueError(f'No firmware-safe 10-degree path from {start} to {goal}')

    cur_m5 = int(start[2])
    goal_m5 = int(goal[2])
    steps: list[dict[str, Any]] = []
    for s in base_steps:
        m = list(s['m'])
        next_m3, next_m4 = int(s['state'][0]), int(s['state'][1])
        if cur_m5 != goal_m5:
            delta = 10 if goal_m5 > cur_m5 else -10
            cand_m5 = cur_m5 + delta
            if planner.safe((next_m3, next_m4, cand_m5, 90)):
                m[2] = 1 if delta > 0 else 2
                cur_m5 = cand_m5
        steps.append({'m': m, 'state': [next_m3, next_m4, cur_m5]})
    while cur_m5 != goal_m5:
        delta = 10 if goal_m5 > cur_m5 else -10
        cur_m5 += delta
        steps.append({'m': [0, 0, 1 if delta > 0 else 2], 'state': [g2[0], g2[1], cur_m5]})
    return steps


def grasp_sweet_spot(
    m3: int,
    m4: int,
    m5: int = 0,
    *,
    target_type: str = 'dodecahedron',
    backend: str = 'live',
) -> tuple[float, float]:
    """Return the calibrated base_footprint (x_m, y_m) jaw target for (m3, m4, m5)."""
    T = hand.hand_pose((m3, m4, m5, 90))
    ref = T[:3, :3] @ hand.grasp_reference() + T[:3, 3]
    # SimWorld._jaw_world() adds +0.036 m relative to CAD hand_pose (arm_lateral_offset_m - shoulder_y);
    # on real Z70 hardware, planner.operational_point() uses ref[1] directly (-0.0123 m).
    if backend == 'sim':
        cad_to_cam_y = float(perception.calibration().get('arm_lateral_offset_m', 0.024)) - float(hand.CAD['shoulder_in_base_m'][1])
        pad_forward_m = 0.025 if target_type == 'dodecahedron' else 0.0
        return float(ref[0]) + pad_forward_m, float(ref[1]) + cad_to_cam_y
    # Empirical real-Z70 lateral midpoint (+0.005 m) measured from live pre-grip frames.
    return float(ref[0]), float(ref[1]) + 0.017


def _contour_floor_yaw(image: np.ndarray, bbox: list[int], color: str, thresholds=None) -> tuple[float, float, float]:
    """Estimate principal floor-plane orientation (rad) and (length_m, width_m) from a live HSV mask."""
    x, y, w, h = bbox
    crop = image[y:y + h, x:x + w]
    if crop.size == 0:
        return 0.0, 0.0, 0.0
    cfg = (thresholds or perception.colors()).get(color)
    if not cfg:
        return 0.0, 0.0, 0.0
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array([cfg['h'][0], cfg['s'][0], cfg['v'][0]]),
        np.array([cfg['h'][1], cfg['s'][1], cfg['v'][1]]),
    )
    ys, xs = np.nonzero(mask)
    if len(xs) < 20:
        return 0.0, 0.0, 0.0
    step = max(1, len(xs) // 400)
    cam = perception.front_camera()
    sx = cam.width / image.shape[1]
    sy = cam.height / image.shape[0]
    offset_x = float(perception.calibration()['front_camera_x_m'])
    pts = []
    for px, py in zip(xs[::step], ys[::step]):
        p = cam.pixel_to_floor((x + float(px)) * sx, (y + float(py)) * sy)
        if p is not None and 0.0 < p['forward_mm'] < 3000.0:
            pts.append([p['forward_mm'] / 1000.0 + offset_x, p['left_mm'] / 1000.0])
    if len(pts) < 10:
        return 0.0, 0.0, 0.0
    arr = np.asarray(pts, dtype=float)
    centered = arr - arr.mean(axis=0)
    cov = np.cov(centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    major = eigvecs[:, 1]
    minor = eigvecs[:, 0]
    yaw = math.atan2(float(major[1]), float(major[0]))
    length_m = float(np.ptp(centered @ major))
    width_m = float(np.ptp(centered @ minor))
    return yaw, length_m, width_m


def detect_pickup_target(
    image: np.ndarray,
    *,
    color: str,
    target_type: str = 'dodecahedron',
    thresholds: dict | None = None,
    min_px: int = 24,
    max_range_m: float = 1.6,
) -> dict[str, Any] | None:
    """Detect the best pickup target in a live front-camera BGR frame."""
    blobs = [
        b for b in perception.front_objects(image, thresholds=thresholds)
        if b.get('color') == color
        and b.get('size_px', 0.0) >= min_px
        and math.hypot(b['position'][0], b['position'][1]) <= max_range_m
    ]
    if not blobs:
        return None
    best = min(blobs, key=lambda b: math.hypot(b['position'][0] - 0.42, b['position'][1]))
    out = dict(best)
    if target_type == 'cloth':
        yaw, length_m, width_m = _contour_floor_yaw(image, best['bbox'], color, thresholds=thresholds)
        out['yaw_rad'] = yaw
        out['length_m'] = length_m
        out['width_m'] = width_m
    else:
        out['yaw_rad'] = 0.0
    return out


def verify_lifted_front(
    image: np.ndarray,
    *,
    color: str,
    floor_spot: tuple[float, float],
    pregrip_jaw: tuple[float, float, float],
    transfer_mode: bool = True,
    thresholds: dict | None = None,
) -> dict[str, Any]:
    """Verify the target is elevated in the jaw column and gone from its floor spot."""
    cam = perception.front_camera()
    camera_x = float(perception.calibration()['front_camera_x_m'])
    J = np.asarray(pregrip_jaw, dtype=float)
    held: list[dict[str, Any]] = []
    sx = cam.width / image.shape[1]
    sy = cam.height / image.shape[0]
    for b in perception.detect(image, thresholds=thresholds):
        if b['color'] != color:
            continue
        ray = cam.pixel_to_ray(b['pixel'][0] * sx, b['pixel'][1] * sy)
        contact_px = b.get('contact_px', b['pixel'])
        contact_ray = cam.pixel_to_ray(contact_px[0] * sx, contact_px[1] * sy)
        C = np.array([camera_x, 0.0, cam.h / 1000.0])
        if ray[0] <= 0 or contact_ray[0] <= 0:
            continue
        X = C + ray * (J[0] - camera_x) / ray[0]
        bottom_z = float((C + contact_ray * (J[0] - camera_x) / contact_ray[0])[2])
        if X[2] > 0.060 and bottom_z > 0.018 and abs(X[1] - J[1]) < 0.085 and 0.015 < X[2] - J[2] < 0.45:
            held.append(dict(pixel=b['pixel'], object_at_jaw_depth=X.tolist(), bottom_z_m=bottom_z))
    held_ok = len(held) == 1
    if len(held) > 1:
        pts = [np.asarray(c['object_at_jaw_depth'], float) for c in held]
        if all(float(np.linalg.norm(a - b)) <= OBJECT_SIZE_M * 1.35 for a in pts for b in pts):
            held_ok = True
    floor_blobs = perception.front_objects(image, thresholds=thresholds)
    floor_gone = not any(
        b['color'] == color and (
            math.dist(b['position'][:2], floor_spot[:2]) <= 0.12
            or math.dist(b['position'][:2], J[:2]) <= 0.12
        )
        for b in floor_blobs
    )
    # In transfer_mode (flag=2), TRANSFER_POS (x=0.157 m, z=0.347 m) sits above/behind the front camera
    # (x=0.275 m), so the lifted object leaves the front FOV; floor_gone confirms it was removed from the floor.
    verified = bool(floor_gone if transfer_mode else (held_ok and floor_gone))
    return dict(verified=verified, held=held_ok, floor_gone=floor_gone, candidates=held)


def _decode_bgr(jpeg: bytes) -> np.ndarray:
    arr = np.frombuffer(jpeg, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError('Failed to decode JPEG camera frame')
    return img


class GatewayPickupClient:
    """HTTP client for the shared Z70 ROS gateway (`/api/ros/*`) on live or sim bringup."""

    def __init__(
        self,
        base_url: str = 'http://127.0.0.1:57020',
        *,
        token_file: str | Path | None = None,
        timeout_s: float = 15.0,
    ):
        self.base_url = base_url.rstrip('/')
        self.timeout_s = float(timeout_s)
        self.session = requests.Session()
        tf = Path(token_file) if token_file else Path.cwd() / '.local' / 'service-token'
        if tf.is_file():
            tok = tf.read_text(encoding='ascii').strip()
            if tok:
                self.session.headers['Authorization'] = f'Bearer {tok}'

    def state_bundle(self) -> dict[str, Any]:
        r = self.session.get(f'{self.base_url}/api/ros/state', timeout=self.timeout_s)
        r.raise_for_status()
        return r.json()

    def status(self) -> dict[str, Any]:
        bundle = self.state_bundle()
        data = (bundle.get('state') or {}).get('data')
        return dict(data) if isinstance(data, dict) else {}

    def arm_estimate(self) -> dict[str, Any]:
        bundle = self.state_bundle()
        data = (bundle.get('arm') or {}).get('data')
        return dict(data) if isinstance(data, dict) else {}

    def select_camera(self, camera: str) -> dict[str, Any]:
        r = self.session.post(f'{self.base_url}/api/ros/camera/select', json={'camera': camera}, timeout=self.timeout_s)
        r.raise_for_status()
        return r.json()

    def frame_jpeg(self, camera: str = 'front', *, retries: int = 3) -> tuple[bytes, str]:
        last_err: Exception | None = None
        for attempt in range(max(1, retries)):
            r = self.session.post(f'{self.base_url}/api/ros/frame', json={'camera': camera}, timeout=self.timeout_s)
            if r.status_code == 503 and attempt + 1 < retries:
                time.sleep(2.0)
                continue
            try:
                r.raise_for_status()
            except Exception as exc:
                last_err = exc
                raise
            tag = r.headers.get('X-Z70-Camera', camera)
            return r.content, tag
        assert last_err is not None
        raise last_err

    def rpc(self, method: str, params: Any = None, timeout_ms: int = 12000) -> dict[str, Any]:
        payload = {'method': method, 'params': [] if params is None else params, 'timeoutMs': int(timeout_ms)}
        r = self.session.post(f'{self.base_url}/api/ros/rpc', json=payload, timeout=max(self.timeout_s, timeout_ms / 1000.0 + 3.0))
        r.raise_for_status()
        return r.json()

    def stop(self, scope: int = 3) -> dict[str, Any]:
        r = self.session.post(f'{self.base_url}/api/ros/stop', json={'scope': int(scope)}, timeout=self.timeout_s)
        r.raise_for_status()
        return r.json()


@dataclass
class BootstrapConfig:
    color: str = 'yellow'
    target_type: str = 'dodecahedron'   # 'dodecahedron' | 'cloth'
    cloth_profile: str = 'thick_cloth'  # 'thick_cloth' | 'medium_cloth' | 'flat_cloth'
    task: str = ''
    backend: str = 'live'
    capture_gripper: bool = False
    release_and_stow: bool = True
    max_align_pulses: int = 32
    xy_tol_m: float = 0.005
    contact_to_center_x_m: float = 0.025
    forward_gain: float = 0.65
    yaw_gain_pos: float = 0.70
    yaw_gain_neg: float = 0.65
    rc_settle_s: float = 5.0
    deploy_settle_s: float = 3.0
    step_settle_s: float = 0.85
    grip_settle_s: float = 2.0
    lift_settle_s: float = 2.0
    release_settle_s: float = 2.5
    camera_switch_settle_s: float = 2.0
    thresholds: dict | None = None

    def profile_key(self) -> str:
        return 'dodecahedron' if self.target_type == 'dodecahedron' else self.cloth_profile

    def task_prompt(self) -> str:
        if self.task:
            return self.task
        if self.target_type == 'cloth':
            return f'pick up the {self.color} cloth'
        return f'pick up the {self.color} dodecahedron'


class VisualBootstrapCollector:
    """Closed-loop visual servo + verified floor grasp + post-grasp hold + EpisodeRecorder."""

    def __init__(
        self,
        client: Any,
        *,
        dataset_dir: str | Path = DEFAULT_DATASET_DIR,
        config: BootstrapConfig | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.client = client
        self.config = config or BootstrapConfig()
        self.sleep = sleep
        self.recorder = EpisodeRecorder(dataset_dir)
        self._seq = 0
        self._rc_active = False
        self._joints = {'m3': 0.0, 'm4': 0.0, 'm5': 0.0, 'm6': 0.0}
        self._arm_state = 'IN_ROBOT'

    def _safety_check(self) -> dict[str, Any]:
        status = self.client.status() or {}
        if status.get('error_code', 0):
            raise RuntimeError(f"Robot error_code={status['error_code']}")
        if status.get('in_cleaning') or status.get('in_returning'):
            raise RuntimeError('Robot is cleaning or returning to dock')
        min_batt = int(os.environ.get('Z70_MIN_BATTERY', '15'))
        if status.get('battery', 100) <= min_batt:
            raise RuntimeError(f"Battery {status.get('battery')}% <= {min_batt}% threshold")
        return status

    def _read_front(self) -> tuple[bytes, np.ndarray]:
        jpeg, tag = self.client.frame_jpeg('front')
        if tag != 'front':
            self.client.select_camera('front')
            self.sleep(self.config.camera_switch_settle_s)
            jpeg, tag = self.client.frame_jpeg('front')
        return jpeg, _decode_bgr(jpeg)

    def _start_rc(self) -> None:
        if not self._rc_active:
            self.client.rpc('app_rc_start', [])
            self.sleep(self.config.rc_settle_s)
            self._rc_active = True

    def _end_rc(self) -> None:
        if self._rc_active:
            try:
                self.client.rpc('app_rc_stop', [])
            finally:
                self.client.rpc('app_rc_end', [])
                self._rc_active = False

    def _record_and_send_base(self, front_jpeg: bytes, velocity: float, omega: float, duration_ms: int) -> None:
        self._start_rc()
        self._seq += 1
        vel = float(max(-0.22, min(0.22, velocity)))
        om = float(max(-0.50, min(0.50, omega)))
        dur = int(max(100, min(800, round(duration_ms))))
        action = {
            'has_base': True, 'v_x': vel, 'omega_z': om, 'duration_ms': dur,
            'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': 0,
        }
        self.recorder.record_step(
            action=action,
            state={'arm_state': self._arm_state},
            arm=dict(self._joints),
            front_jpeg=front_jpeg,
            front_age_s=0.0,
        )
        self.client.rpc('app_rc_move', [{'velocity': vel, 'omega': om, 'duration': dur, 'seqnum': self._seq}])
        if self.config.backend == 'live':
            self.sleep(dur / 1000.0 + 0.9)
            self.client.rpc('app_rc_stop', [])
        else:
            self.sleep(max(0.15, dur / 1000.0 + 0.1))

    def _record_and_send_arm(self, front_jpeg: bytes, m_codes: list[int], next_state: list[int]) -> None:
        self._end_rc()
        signed = [1 if c == 1 else (-1 if c == 2 else 0) for c in m_codes]
        action = {
            'has_base': False, 'v_x': 0.0, 'omega_z': 0.0, 'duration_ms': 0,
            'has_arm': True, 'arm_steps': [0, 0, signed[0], signed[1], signed[2]], 'gripper': 0,
        }
        self.recorder.record_step(
            action=action,
            state={'arm_state': self._arm_state},
            arm=dict(self._joints),
            front_jpeg=front_jpeg,
            front_age_s=0.0,
        )
        self.client.rpc('app_arm_move', {'m': list(m_codes)})
        self._joints.update(m3=float(next_state[0]), m4=float(next_state[1]), m5=float(next_state[2]))
        self._arm_state = 'IN_PROCESS_POS'
        self.sleep(self.config.step_settle_s)

    def _align_to_sweet_spot(self, sweet_x: float, sweet_y: float, *, max_pulses: int) -> dict[str, Any]:
        target = None
        for _ in range(max_pulses):
            self._safety_check()
            front_jpeg, img = self._read_front()
            target = detect_pickup_target(
                img,
                color=self.config.color,
                target_type=self.config.target_type,
                thresholds=self.config.thresholds,
            )
            if target is None:
                raise LookupError(f"Target {self.config.color!r} lost during visual servo")
            tx = float(target['position'][0]) + (self.config.contact_to_center_x_m if self.config.target_type == 'dodecahedron' else 0.0)
            ty = float(target['position'][1])
            dx = tx - sweet_x
            dy = ty - sweet_y
            if abs(dx) <= self.config.xy_tol_m and abs(dy) <= self.config.xy_tol_m:
                break
            # During far approach (>12 cm), keep ball roughly centered (3.5 cm) and take larger forward strides;
            # inside 12 cm, tighten to live_tol (10 mm live to avoid wheel-stiction hunting, xy_tol_m in sim).
            fine_tol = max(self.config.xy_tol_m, 0.010) if self.config.backend == 'live' else self.config.xy_tol_m
            lat_tol = 0.035 if abs(dx) > 0.12 else fine_tol
            if abs(dx) <= fine_tol and abs(dy) <= fine_tol:
                break
            if abs(dy) > lat_tol:
                angle = math.atan2(dy, max(tx, 0.15))
                gain = self.config.yaw_gain_pos if angle >= 0 else self.config.yaw_gain_neg
                min_om = 0.25 if self.config.backend == 'live' else 0.12
                omega = math.copysign(0.40 if abs(angle) > 0.12 else max(min_om, 0.20 if abs(angle) > 0.05 else min_om), angle)
                dur_ms = int(min(700, max(120, abs(angle) / (abs(omega) * gain) * 1000.0)))
                self._record_and_send_base(front_jpeg, 0.0, omega, dur_ms)
            else:
                if abs(dx) > 0.12:
                    vel = math.copysign(0.20, dx)
                    dur_ms = int(min(800, max(150, abs(dx) / (abs(vel) * self.config.forward_gain) * 1000.0)))
                else:
                    vel = math.copysign(0.08 if abs(dx) > 0.04 else 0.03, dx)
                    dur_ms = int(min(500, max(100, abs(dx) / (abs(vel) * self.config.forward_gain) * 1000.0)))
                self._record_and_send_base(front_jpeg, vel, 0.0, dur_ms)
        self._end_rc()
        if target is None:
            raise LookupError(f"Target {self.config.color!r} not visible")
        tx = float(target['position'][0]) + (self.config.contact_to_center_x_m if self.config.target_type == 'dodecahedron' else 0.0)
        ty = float(target['position'][1])
        if abs(tx - sweet_x) > 0.030 or abs(ty - sweet_y) > 0.025:
            raise LookupError(f'Alignment did not converge (dx={tx - sweet_x:+.3f}m, dy={ty - sweet_y:+.3f}m)')
        return target

    def run_episode(self, *, dry_run: bool = True) -> dict[str, Any]:
        """Run one visual-servo pickup episode (dry_run=True inspects & plans without moving)."""
        status = self._safety_check()
        front_jpeg, img = self._read_front()
        target = detect_pickup_target(
            img,
            color=self.config.color,
            target_type=self.config.target_type,
            thresholds=self.config.thresholds,
        )
        if target is None:
            return {'ok': False, 'dry_run': dry_run, 'reason': 'target_not_visible', 'color': self.config.color}

        if self.config.target_type == 'dodecahedron':
            goal_m3, goal_m4 = (250, 115) if self.config.backend == 'sim' else (250, 105)
        else:
            goal_m3, goal_m4 = GRASP_PROFILES[self.config.profile_key()]
        goal_m5 = solve_wrist_m5(goal_m3, goal_m4, target['yaw_rad']) if self.config.target_type == 'cloth' else 0
        sweet_x, sweet_y = grasp_sweet_spot(
            goal_m3, goal_m4, goal_m5,
            target_type=self.config.target_type,
            backend=self.config.backend,
        )
        steps = plan_firmware_trajectory((150, 45, 0), (goal_m3, goal_m4, goal_m5))

        plan_summary = {
            'target': target,
            'grasp_joints_deg': [goal_m3, goal_m4, goal_m5],
            'sweet_spot_m': [round(sweet_x, 4), round(sweet_y, 4)],
            'delta_m': [round(target['position'][0] - sweet_x, 4), round(target['position'][1] - sweet_y, 4)],
            'descent_steps': len(steps),
            'battery': status.get('battery'),
        }
        if dry_run:
            return {'ok': True, 'dry_run': True, 'plan': plan_summary}

        handle = self.recorder.start_episode(
            task=self.config.task_prompt(),
            backend=self.config.backend,
            metadata={
                'collector': 'visual_bootstrap_v1',
                'color': self.config.color,
                'target_type': self.config.target_type,
                'grasp_joints_deg': [goal_m3, goal_m4, goal_m5],
            },
        )
        verified = False
        note = ''
        try:
            # 1. Pre-deploy visual alignment.
            # On live Z70, stage +14 cm further back so the vendor foreground clutter check never refuses unstow.
            stage_x = sweet_x + 0.14 if self.config.backend == 'live' else sweet_x
            self._align_to_sweet_spot(stage_x, sweet_y, max_pulses=self.config.max_align_pulses)

            # 2. Enter manual arm mode (flag=1 on real Z70 per executor.py; flag=2 in sim for transfer lift) and deploy arm.
            pickup_flag = 2 if self.config.backend == 'sim' else 1
            self.client.rpc('app_pick_up_enter_exit', {'flag': pickup_flag})
            if self.config.backend == 'live' and self.config.deploy_settle_s > 0:
                self.sleep(4.0)
            self.client.rpc('app_arm_out_compartment', {})
            if self.config.backend == 'live' and self.config.deploy_settle_s > 0:
                # Poll common_status action_bits (2 or 3 = WORKING_POS) so arm steps never fire mid-unstow.
                deployed = False
                for i in range(50):
                    st = self.client.state_bundle().get('state') or {}
                    common = int(st.get('common_status') or 0)
                    action_bits = (common >> 6) & 15
                    grab_mode = (common >> 10) & 3
                    if action_bits in (2, 3) and grab_mode in (1, 2):
                        deployed = True
                        break
                    if i == 16 and action_bits == 0:
                        # Vendor clutter check refused unstow; back up ~15 cm and retry once.
                        for _ in range(2):
                            fj, _ = self._read_front()
                            self._record_and_send_base(fj, -0.10, 0.0, 800)
                        self._end_rc()
                        self.client.rpc('app_pick_up_enter_exit', {'flag': 1})
                        self.sleep(2.0)
                        self.client.rpc('app_arm_out_compartment', {})
                    self.sleep(0.5)
                if not deployed:
                    raise LookupError('Arm refused to unstow (clutter check or hardware fault)')
                self.sleep(1.0)
            else:
                self.sleep(self.config.deploy_settle_s)
            self._joints = {'m3': 150.0, 'm4': 45.0, 'm5': 0.0, 'm6': 90.0}
            self._arm_state = 'WORKING_POS'

            # 3. Post-deploy re-acquisition and fine alignment to grasp sweet spot.
            target = self._align_to_sweet_spot(sweet_x, sweet_y, max_pulses=16)
            floor_spot = (float(target['position'][0]), float(target['position'][1]))
            if self.config.target_type == 'cloth':
                goal_m5 = solve_wrist_m5(goal_m3, goal_m4, target['yaw_rad'])
                steps = plan_firmware_trajectory((150, 45, 0), (goal_m3, goal_m4, goal_m5))

            # 4. Collision-checked coordinated multi-axis descent + wrist roll.
            for step in steps:
                self._safety_check()
                front_jpeg, _ = self._read_front()
                self._record_and_send_arm(front_jpeg, step['m'], step['state'])

            # 5. Pre-grip observation (front + optional gripper frame) & deterministic close + hold.
            front_jpeg, _ = self._read_front()
            gripper_jpeg = None
            if self.config.capture_gripper:
                try:
                    self.client.select_camera('gripper')
                    self.sleep(self.config.camera_switch_settle_s)
                    gripper_jpeg, _ = self.client.frame_jpeg('gripper')
                except Exception as exc:
                    print(f'[visual_bootstrap] gripper capture skipped ({exc}); continuing with front camera', flush=True)
                finally:
                    try:
                        self.client.select_camera('front')
                        self.sleep(self.config.camera_switch_settle_s)
                    except Exception:
                        pass

            pregrip_jaw = tuple(planner.measured_point(
                (goal_m3, goal_m4, goal_m5),
                planner._CALIBRATION['effective_jaw_from_elbow_m'],
            ))
            self.recorder.record_step(
                action={
                    'has_base': False, 'v_x': 0.0, 'omega_z': 0.0, 'duration_ms': 0,
                    'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': -1,
                },
                state={'arm_state': self._arm_state},
                arm=dict(self._joints),
                front_jpeg=front_jpeg,
                front_age_s=0.0,
                gripper_jpeg=gripper_jpeg,
                gripper_age_s=0.0 if gripper_jpeg else None,
            )
            self.client.rpc('app_grip', {'flag': 0})
            self._joints['m6'] = 0.0
            self.sleep(self.config.grip_settle_s)

            # 6. Deterministic post-grasp transfer hold (upward lift only, never descend).
            for _ in range(2):
                self.client.rpc('app_arm_direction_move', {'direction': 1})
                self.sleep(self.config.lift_settle_s)

            after_jpeg, lifted_img = self._read_front()
            (handle.root / 'frames' / 'front' / 'after_lift.jpg').write_bytes(after_jpeg)
            check = verify_lifted_front(
                lifted_img,
                color=self.config.color,
                floor_spot=floor_spot,
                pregrip_jaw=pregrip_jaw,
                transfer_mode=(self.config.backend == 'sim'),
                thresholds=self.config.thresholds,
            )
            verified = bool(check['verified'])
            note = 'verified_lift' if verified else f"unverified_lift(held={check['held']},floor_gone={check['floor_gone']})"
            return {
                'ok': verified,
                'dry_run': False,
                'episode_id': handle.episode_id,
                'episode_dir': str(handle.root),
                'steps': handle.step_count,
                'verification': check,
                'plan': plan_summary,
            }
        except Exception as exc:
            note = f'error:{type(exc).__name__}:{exc}'
            try:
                self._end_rc()
            except Exception:
                pass
            raise
        finally:
            self.recorder.finish_episode(success=verified, note=note)
            if self.config.release_and_stow:
                try:
                    self._end_rc()
                    self.client.rpc('app_pick_up_enter_exit', {'flag': 1})
                    self.client.rpc('app_put_down', {'flag': 0})
                    self.sleep(self.config.release_settle_s)
                    self.client.rpc('app_arm_in_compartment', {})
                    self.sleep(self.config.deploy_settle_s)
                    self.client.rpc('app_pick_up_enter_exit', {'flag': 0})
                    self._arm_state = 'IN_ROBOT'
                    self._joints = {'m3': 0.0, 'm4': 0.0, 'm5': 0.0, 'm6': 0.0}
                except Exception:
                    pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description='Visual-servo pickup & LeRobot dataset collector for real Z70 bootstrap.'
    )
    parser.add_argument('--url', default='http://127.0.0.1:57020', help='ROS gateway URL (:57020 live, :57080 sim)')
    parser.add_argument('--color', default='yellow', help='Target HSV color from z70_manipulation/config/colors.yaml')
    parser.add_argument('--target-type', choices=('dodecahedron', 'cloth'), default='dodecahedron')
    parser.add_argument('--cloth-profile', choices=('thick_cloth', 'medium_cloth', 'flat_cloth'), default='thick_cloth')
    parser.add_argument('--dataset', type=Path, default=DEFAULT_DATASET_DIR, help='Output LeRobot episode directory')
    parser.add_argument('--episodes', type=int, default=1, help='Number of episodes to collect')
    parser.add_argument('--capture-gripper', action='store_true', help='Also switch to gripper lens right before grip')
    parser.add_argument('--no-release', action='store_true', help='Leave object gripped after lift verification')
    parser.add_argument('--live', action='store_true', help='Execute real motion (default is dry-run inspection only)')
    args = parser.parse_args(argv)

    cfg = BootstrapConfig(
        color=args.color,
        target_type=args.target_type,
        cloth_profile=args.cloth_profile,
        backend='sim' if ':57080' in args.url or ':57110' in args.url else 'live',
        capture_gripper=args.capture_gripper,
        release_and_stow=not args.no_release,
    )
    client = GatewayPickupClient(args.url)
    collector = VisualBootstrapCollector(client, dataset_dir=args.dataset, config=cfg)

    for idx in range(args.episodes):
        if idx > 0 and args.live:
            reply = input(f'\nReset target for episode {idx + 1}/{args.episodes} and press Enter (or q to quit): ').strip().lower()
            if reply == 'q':
                break
        result = collector.run_episode(dry_run=not args.live)
        print(json.dumps(result, indent=2, default=str))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
