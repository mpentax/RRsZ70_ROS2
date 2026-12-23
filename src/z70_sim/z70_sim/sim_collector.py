"""Scripted Z70 expert rollout generator for sim_z70 -> EpisodeRecorder datasets.

Supports dodecahedrons (past trial targets) and garments (socks, underwear, shirts,
plus heavier hoodies/jeans requiring edge-grasp + backward tow).
Canonical 6-D Z70 VLA action space: [v_x, omega_z, dm3, dm4, dm5, gripper].
"""
import argparse
import math
from pathlib import Path
from typing import Any

import numpy as np

from z70_description import arm_model as hand
from z70_description.arm_model import JOINT_STEP_DEG, LIMITS, vendor_forward
from z70_driver.recorder import EpisodeRecorder
from z70_sim.world import COLOR_RGBA, OBJECT_SIZE_M, SimWorld

ITEM_PROFILES: dict[str, dict[str, Any]] = {
    'dodecahedron': {'shape': 'cube', 'size': None, 'tow': False},
    'sock': {'shape': 'box', 'size': (0.025, 0.040, 0.010), 'tow': False},
    'underwear': {'shape': 'box', 'size': (0.035, 0.045, 0.010), 'tow': False},
    'shirt': {'shape': 'box', 'size': (0.055, 0.065, 0.014), 'tow': False},
    'hoodie': {'shape': 'box', 'size': (0.080, 0.095, 0.020), 'tow': True},
}


def _step_toward(cur: float, target: float, deadband: float = JOINT_STEP_DEG * 0.5) -> int:
    diff = target - cur
    if diff > deadband:
        return 1
    if diff < -deadband:
        return 2  # Roborock vendor step convention: 1 = +step, 2 = -step
    return 0


def _solve_joint_targets(world: SimWorld, target_world: np.ndarray) -> tuple[float, float]:
    """Grid-search reachable (m3, m4) minimizing jaw_world distance to target_world."""
    best_dist = float('inf')
    best_pair = (float(world.joints['m3']), float(world.joints['m4']))
    saved = dict(world.joints)
    m3_lo, m3_hi = int(LIMITS['m3'][0]), int(LIMITS['m3'][1])
    m4_lo, m4_hi = int(LIMITS['m4'][0]), int(LIMITS['m4'][1])
    m3_cur, m4_cur = int(round(world.joints['m3'])), int(round(world.joints['m4']))
    step = int(round(JOINT_STEP_DEG))
    m3_vals = sorted(set([m3_lo, m3_hi] + [v for v in range(m3_lo, m3_hi + 1) if (v - m3_cur) % step == 0]))
    m4_vals = sorted(set([m4_lo, m4_hi] + [v for v in range(m4_lo, m4_hi + 1) if (v - m4_cur) % step == 0]))
    try:
        for m3 in m3_vals:
            for m4 in m4_vals:
                if vendor_forward(m3, m4)[1][0] > 0.367:
                    continue
                world.joints['m3'] = float(m3)
                world.joints['m4'] = float(m4)
                try:
                    jaw = world._jaw_world()
                except ValueError:
                    continue
                d = float(np.linalg.norm(jaw - target_world))
                if d < best_dist:
                    best_dist = d
                    best_pair = (float(m3), float(m4))
    finally:
        world.joints = saved
        world._sync_kinematics()
    return best_pair


def collect_sim_episodes(
    output_dir: str | Path,
    *,
    num_episodes: int = 200,
    sim_profile: str = 'sim_z70',
    categories: tuple[str, ...] = ('dodecahedron', 'sock', 'underwear', 'shirt', 'hoodie'),
    camera_mode: str = 'front',
    seed: int = 42,
    max_steps: int = 42,
) -> dict[str, Any]:
    """Generate randomized scripted-expert pickup & tow episodes in MuJoCo.

    Calibrated to real Z70 hardware (episode_000009): grasp sweet spot at
    x ~= 0.427 m (m3 ~= 250 deg, m4 ~= 105 deg) with front camera active so
    both arm/jaws and target stay visible without camera-switch latency.
    """
    rng = np.random.default_rng(seed)
    colors = list(COLOR_RGBA.keys())
    recorder = EpisodeRecorder(output_dir)
    succeeded = 0
    total_steps = 0
    per_cat: dict[str, list[int]] = {c: [0, 0] for c in categories}

    for ep_idx in range(num_episodes):
        cat = categories[ep_idx % len(categories)]
        prof = ITEM_PROFILES[cat]
        color = colors[ep_idx % len(colors)]

        tx = float(rng.uniform(0.37, 0.50))
        ty = float(rng.uniform(-0.08, 0.08))
        half_z = float(prof['size'][2]) if prof['size'] is not None else OBJECT_SIZE_M / 2
        obj: dict[str, Any] = dict(name='target', color=color, category=cat, x=tx, y=ty, z=half_z)
        if prof['size'] is not None:
            obj['shape'] = 'box'
            obj['size'] = prof['size']

        world = SimWorld(objects=[obj], sim_profile=sim_profile, switch_blackout_s=0.0, rng_seed=seed + ep_idx)
        try:
            verb = 'tow' if prof['tow'] else 'pick up'
            task = f'{verb} the {color} {cat}'
            recorder.start_episode(
                task,
                backend=sim_profile,
                metadata={
                    'category': cat, 'tow': prof['tow'], 'camera_mode': camera_mode,
                    'target_xy': [round(tx, 4), round(ty, 4)], 'color': color,
                },
            )

            front_jpeg, _, _, _ = world.render_jpeg()
            front_age_s = 0.0

            world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
            world.handle_rpc('app_arm_out_compartment', [])
            if camera_mode == 'gripper':
                world.handle_rpc('app_change_camera', {'flag': 1})

            grasped = False
            towed = False
            tow_steps_left = 4 if prof['tow'] else 0
            seq = 1

            for step_i in range(max_steps):
                if camera_mode == 'front':
                    front_jpeg, _, _, _ = world.render_jpeg()
                    grip_jpeg = None
                    f_age = 0.0
                    g_age = None
                else:
                    grip_jpeg, _, _, _ = world.render_jpeg()
                    front_age_s += 0.1
                    f_age = round(front_age_s, 3)
                    g_age = 0.0
                m3 = float(world.joints['m3'])
                m4 = float(world.joints['m4'])
                m5 = float(world.joints['m5'])
                m6 = float(world.joints['m6'])
                arm_obs = {'state': 'WORKING_POS', 'joints_deg': {'m3': m3, 'm4': m4, 'm5': m5, 'm6': m6}}

                if grasped and tow_steps_left > 0:
                    vx = -0.10
                    world.handle_rpc('app_rc_move', [{'velocity': vx, 'omega': 0.0, 'duration': 150, 'seqnum': seq}])
                    seq += 1
                    tow_steps_left -= 1
                    towed = tow_steps_left == 0
                    recorder.record_step(
                        action={'policy_id': 'scripted_expert', 'has_base': True, 'v_x': vx, 'omega_z': 0.0,
                                'duration_ms': 150, 'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': 0},
                        state=world.status_dict(), arm=arm_obs,
                        front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                        gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True, 'towed': towed},
                    )
                    total_steps += 1
                    if towed:
                        break
                    continue

                target_pos = world._get_object_pos('target')
                rx, ry, ryaw = world.pose
                dx_w, dy_w = float(target_pos[0] - rx), float(target_pos[1] - ry)
                c, s = math.cos(-ryaw), math.sin(-ryaw)
                rel_x = c * dx_w - s * dy_w
                rel_y = s * dx_w + c * dy_w
                # Align target to the actual calibrated jaw lateral plane (y ~= +0.024 m in sim_z70)
                jaw_y_ref = -0.012 + float(getattr(world, 'jaw_lateral_offset_m', 0.0))
                bearing = math.atan2(rel_y - jaw_y_ref, max(0.05, rel_x))

                if abs(bearing) > 0.07:
                    omega = max(-0.6, min(0.6, bearing * 2.5))
                    world.handle_rpc('app_rc_move', [{'velocity': 0.0, 'omega': omega, 'duration': 120, 'seqnum': seq}])
                    seq += 1
                    recorder.record_step(
                        action={'policy_id': 'scripted_expert', 'has_base': True, 'v_x': 0.0, 'omega_z': round(omega, 4),
                                'duration_ms': 120, 'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': 0},
                        state=world.status_dict(), arm=arm_obs,
                        front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                        gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True},
                    )
                    total_steps += 1
                    continue

                if rel_x > 0.445 or rel_x < 0.395:
                    vx = 0.10 if rel_x > 0.445 else -0.10
                    world.handle_rpc('app_rc_move', [{'velocity': vx, 'omega': 0.0, 'duration': 150, 'seqnum': seq}])
                    seq += 1
                    recorder.record_step(
                        action={'policy_id': 'scripted_expert', 'has_base': True, 'v_x': vx, 'omega_z': 0.0,
                                'duration_ms': 150, 'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': 0},
                        state=world.status_dict(), arm=arm_obs,
                        front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                        gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True},
                    )
                    total_steps += 1
                    continue

                goal_m3, goal_m4 = _solve_joint_targets(world, target_pos)
                s3 = _step_toward(m3, goal_m3)
                s4 = _step_toward(m4, goal_m4)
                if s3 == 0 and s4 == 0:
                    world.handle_rpc('app_grip', {})
                    grasped = world.gripped_object is not None
                    recorder.record_step(
                        action={'policy_id': 'scripted_expert', 'has_base': False, 'v_x': 0.0, 'omega_z': 0.0,
                                'duration_ms': 100, 'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': -1},
                        state=world.status_dict(), arm=arm_obs,
                        front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                        gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True, 'grasped': grasped},
                    )
                    total_steps += 1
                    if not prof['tow'] or not grasped:
                        break
                    continue

                before_m = (world.joints['m3'], world.joints['m4'])
                world.handle_rpc('app_arm_move', {'m': [s3, s4, 0]})
                if (world.joints['m3'], world.joints['m4']) == before_m:
                    # Try single-axis or real Z70 [1, 2, 0] (+m3, -m4) reach-guard detour (matches episode_000009)
                    for alt in ([s3, 2, 0], [s3, 0, 0], [0, s4, 0]):
                        if alt == [s3, s4, 0] or alt == [0, 0, 0]:
                            continue
                        world.handle_rpc('app_arm_move', {'m': alt})
                        if (world.joints['m3'], world.joints['m4']) != before_m:
                            s3, s4 = alt[0], alt[1]
                            break
                signed = [1 if s_ == 1 else -1 if s_ == 2 else 0 for s_ in (s3, s4, 0)]
                recorder.record_step(
                    action={'policy_id': 'scripted_expert', 'has_base': False, 'v_x': 0.0, 'omega_z': 0.0,
                            'duration_ms': 100, 'has_arm': True, 'arm_steps': [0, 0, signed[0], signed[1], signed[2]], 'gripper': 0},
                    state=world.status_dict(), arm=arm_obs,
                    front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                    gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True},
                )
                total_steps += 1

            ok = (grasped and towed) if prof['tow'] else grasped
            recorder.finish_episode(success=ok, note='towed' if towed else ('grasped' if grasped else 'missed'))
            per_cat[cat][1] += 1
            if ok:
                succeeded += 1
                per_cat[cat][0] += 1
        finally:
            world.close()

    return {
        'output_dir': str(output_dir),
        'episodes': num_episodes,
        'succeeded': succeeded,
        'total_steps': total_steps,
        'per_category': {k: f'{v[0]}/{v[1]}' for k, v in per_cat.items()},
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Collect randomized Z70 sim expert episodes (dodecahedrons + garments)')
    parser.add_argument('--output', required=True)
    parser.add_argument('--episodes', type=int, default=200)
    parser.add_argument('--profile', default='sim_z70', choices=('sim_oracle', 'sim_z70', 'sim_stress'))
    parser.add_argument('--seed', type=int, default=42)
    args = parser.parse_args()
    print(collect_sim_episodes(args.output, num_episodes=args.episodes, sim_profile=args.profile, seed=args.seed))


if __name__ == '__main__':
    main()
