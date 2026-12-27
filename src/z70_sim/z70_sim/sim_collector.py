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
from z70_sim.world import COLOR_RGBA, OBJECT_SIZE_M, REACH_LIMIT_M, SimWorld

ITEM_PROFILES: dict[str, dict[str, Any]] = {
    'dodecahedron': {'shape': 'dodecahedron', 'size': None, 'tow': False, 'require_m5_align': False},
    # Generic cloth across continuous size/weight ranges: small light cloth (lift) -> large heavy cloth (grasp & tow)
    'cloth_light': {'shape': 'cloth', 'size_range': ((0.020, 0.042), (0.048, 0.082), (0.009, 0.015)), 'tow': False, 'require_m5_align': True},
    'cloth_heavy': {'shape': 'cloth', 'size_range': ((0.042, 0.068), (0.080, 0.120), (0.014, 0.024)), 'tow': True, 'require_m5_align': True},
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
                if vendor_forward(m3, m4)[1][0] > REACH_LIMIT_M:
                    continue
                world.joints['m3'] = float(m3)
                world.joints['m4'] = float(m4)
                try:
                    jaw = world._jaw_world()
                except ValueError:
                    continue
                if world.pickup:
                    from .cloth_plan import envelope
                    if jaw[2] > .08:
                        continue
                    wrist = _solve_m5_target(world, world.objects_spec[0], m3, m4)
                    # Restrict the costly CAD query to plausible working heights.
                    if envelope(m3, m4, wrist)[2][:,:,2].min() < .0015:
                        continue
                diff = jaw - target_world
                d = float(math.sqrt(diff[0] ** 2 + diff[1] ** 2 + (2.0 * diff[2]) ** 2))
                if d < best_dist:
                    best_dist = d
                    best_pair = (float(m3), float(m4))
    finally:
        world.joints = saved
        world._sync_kinematics()
    return best_pair


def _solve_m5_target(world: SimWorld, obj: dict[str, Any], goal_m3: float, goal_m4: float) -> float:
    """Grid-search reachable m5 (0..150 deg, 10 deg steps) aligning pincher jaws across garment width."""
    if not obj.get('require_m5_align', False):
        return 0.0
    saved = dict(world.joints)
    best_err = float('inf')
    best_m5 = float(world.joints['m5'])
    m5_lo, m5_hi = int(LIMITS['m5'][0]), int(LIMITS['m5'][1])
    step = int(round(JOINT_STEP_DEG))
    try:
        world.joints['m3'] = float(goal_m3)
        world.joints['m4'] = float(goal_m4)
        for m5 in range(m5_lo, m5_hi + 1, step):
            world.joints['m5'] = float(m5)
            try:
                T_wh = world._world_hand_pose()
            except ValueError:
                continue
            err = world._jaw_pinch_alignment_deg(obj, T_wh)
            if err < best_err:
                best_err = err
                best_m5 = float(m5)
    finally:
        world.joints = saved
        world._sync_kinematics()
    return best_m5


def record_expert_suffix(world, obj, recorder, front_jpeg, *, camera_mode='gripper',
                         max_steps=56, variant='normal', noise=None, front_age_s=0.0, ridge=None):
    """Record expert actions from an already deployed robot through its first close."""
    if not world.deployed:
        recorder.finish_episode(success=False, note='blocked:' + world.last_arm_result)
        return False, 0
    total_steps = 0
    prof = ITEM_PROFILES[obj['category']]
    perturbed = False
    grasped = lifted = False
    blocked = False
    seq = 1

    if ridge:
        from .ridge_expert import arm
        _, _, _, descent, base = ridge
        descent, base = list(descent), list(base)

    for step_i in range(max_steps):
        disturbed = False
        # Apply disturbances before capturing observations, never as expert labels.
        if not perturbed and variant == 'base' and world.joints['m3'] >= 190:
            pose_before = tuple(world.pose)
            direction = int(noise.choice([-1, 1]))
            result = world.handle_rpc('app_rc_move', [{'velocity': direction * 0.14,
                'omega': direction * 0.38, 'duration': 240, 'seqnum': seq}])
            seq += 1
            if result[0] != 'ok':
                world.last_arm_result = 'disturbance_rejected'
                blocked = True
                break
            disturbed = perturbed = True
            if ridge:
                # Undo the observed disturbance in two speed-limited pulses before
                # continuing. Midpoint integration shortens the two chords by cos(yaw/4).
                dx, dy = np.subtract(world.pose[:2], pose_before[:2])
                turn = math.remainder(world.pose[2]-pose_before[2], math.tau)
                heading = pose_before[2]+turn/2
                drift = dx*math.cos(heading) + dy*math.sin(heading)
                vx = -drift / (.5*.65*math.cos(turn/4))
                omega = -turn / (.5*(.70 if turn<0 else .65))
                base[:0] = [(vx, omega)]*2
        if ridge and not perturbed and variant in ('near','overshoot') and not base and len(descent) == 1:
            wrist = 30 if variant == 'near' else 60
            if not world._apply_arm_target(dict(world.joints, m5=wrist)):
                blocked = True
                break
            world._sync_kinematics()
            disturbed = perturbed = True
        if not ridge and not perturbed and variant in ('near', 'overshoot') and world.joints['m3'] >= 240:
            pos = world._get_object_pos('target')
            goal = _solve_m5_target(world, obj, *_solve_joint_targets(world, pos))
            offset = 30 if variant == 'near' else 60
            wrist = goal + offset if goal + offset <= 150 else goal - offset
            world._apply_arm_target(dict(world.joints, m5=wrist))
            world._sync_kinematics()
            perturbed = True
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

        target_pos = world._get_object_pos('target')
        if ridge and (base or descent or m5):
            vx = omega = 0.
            signed = (0,0,0)
            # Stage the elevated arm before the base perturbation. This leaves
            # room for the disturbance without driving through the garment.
            staging = variant == 'base' and not perturbed and m3 < 190 and len(descent)>1
            driving = bool(base) and not staging
            if driving:
                vx, omega = base.pop(0)
                result = world.handle_rpc('app_rc_move', [dict(
                    velocity=vx, omega=omega, duration=250, seqnum=seq)])
                seq += 1
                applied = result[0] == 'ok'
            else:
                if m5 and len(descent)>1 and not disturbed and variant == 'wrist':
                    signed = (*descent.pop(0)[:2], -1)
                else:
                    signed = (0,0,-1) if m5 else descent.pop(0)
                applied = arm(world, signed)
            if not applied:
                if driving:
                    world.last_arm_result = 'drive_rejected'
                blocked = True
                break
            recorder.record_step(
                action=dict(policy_id='scripted_expert', has_base=driving, v_x=vx, omega_z=omega,
                            duration_ms=250 if driving else 100, has_arm=not driving,
                            arm_steps=[0,0,*signed], gripper=0),
                state=world.status_dict(), arm=arm_obs,
                front_jpeg=front_jpeg if camera_mode=='front' or step_i==0 else None,
                front_age_s=f_age, gripper_jpeg=grip_jpeg, gripper_age_s=g_age,
                outcome=dict(ok=True, disturbance_before_action=disturbed))
            total_steps += 1
            continue
        rx, ry, ryaw = world.pose
        dx_w, dy_w = float(target_pos[0] - rx), float(target_pos[1] - ry)
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        rel_x = c * dx_w - s * dy_w
        rel_y = s * dx_w + c * dy_w
        # Align target to the actual calibrated jaw lateral plane (y ~= +0.024 m in sim_z70)
        jaw_y_ref = -0.012 + float(getattr(world, 'jaw_lateral_offset_m', 0.0))
        bearing = math.atan2(rel_y - jaw_y_ref, max(0.05, rel_x))

        if not ridge and abs(bearing) > 0.045:
            omega = max(-0.55, min(0.55, bearing * 2.5))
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

        # Match target rel_x tightly to the discrete floor-contact jaw reach (m3=250, m4=95..105 -> ~0.395..0.425m)
        sz_m = float((obj.get('size') or (0.03, 0.03, OBJECT_SIZE_M / 2))[2])
        if prof.get('require_m5_align', False) and sz_m <= 0.014:
            x_min, x_max = 0.390, 0.420
        elif prof.get('require_m5_align', False):
            x_min, x_max = 0.398, 0.424
        else:
            x_min, x_max = 0.415, 0.432
        if not ridge and (rel_x > x_max or rel_x < x_min):
            vx = 0.14 if rel_x > x_max else -0.10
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

        if ridge:
            s3 = s4 = s5 = 0
        else:
            goal_m3, goal_m4 = _solve_joint_targets(world, target_pos)
            goal_m5 = _solve_m5_target(world, obj, goal_m3, goal_m4)
            s3 = _step_toward(m3, goal_m3)
            s4 = _step_toward(m4, goal_m4)
            s5 = _step_toward(m5, goal_m5)
        if s3 == 0 and s4 == 0 and s5 == 0:
            world.handle_rpc('app_grip', {'flag': 0})
            grasped = world.gripped_object == 'target'
            after = world._get_object_pos('target')
            rise = float(after[2] - target_pos[2])
            # Simulator-only displacement checks, pending physical calibration.
            lifted = grasped and rise >= 0.02
            frames = {}
            if grasped and world.pickup and world.pickup.relative is not None:
                # Outcome views are auxiliary. Never leak the future into action inputs.
                frames['pinch'] = 'pinch.jpg'
                (recorder.active.root / frames['pinch']).write_bytes(world.pinch_jpeg())
                if lifted:
                    frames['lift'] = 'lift.jpg'
                    (recorder.active.root / frames['lift']).write_bytes(world.render_jpeg()[0])
            recorder.record_step(
                action={'policy_id': 'scripted_expert', 'has_base': False, 'v_x': 0.0, 'omega_z': 0.0,
                        'duration_ms': 100, 'has_arm': False, 'arm_steps': [0, 0, 0, 0, 0], 'gripper': -1},
                state=world.status_dict(), arm=arm_obs,
                front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
                gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True, 'grasped': grasped, 'lifted': lifted,
                    'rise_m': rise, 'frames': frames, 'contact': world.last_grasp.get('target')},
            )
            total_steps += 1
            break

        before_m = (world.joints['m3'], world.joints['m4'], world.joints['m5'])
        world.handle_rpc('app_arm_move', {'m': [s3, s4, s5]})
        if (world.joints['m3'], world.joints['m4'], world.joints['m5']) == before_m:
            # Try single-axis or real Z70 [1, 2, s5] (+m3, -m4) reach-guard detour (matches episode_000009)
            for alt in ([s3, 2, s5], [s3, 0, s5], [0, s4, s5], [0, 0, s5]):
                if alt == [s3, s4, s5] or alt == [0, 0, 0]:
                    continue
                world.handle_rpc('app_arm_move', {'m': alt})
                if (world.joints['m3'], world.joints['m4'], world.joints['m5']) != before_m:
                    s3, s4, s5 = alt[0], alt[1], alt[2]
                    break
        if (world.joints['m3'], world.joints['m4'], world.joints['m5']) == before_m:
            blocked = True
            break
        signed = [1 if s_ == 1 else -1 if s_ == 2 else 0 for s_ in (s3, s4, s5)]
        recorder.record_step(
            action={'policy_id': 'scripted_expert', 'has_base': False, 'v_x': 0.0, 'omega_z': 0.0,
                    'duration_ms': 100, 'has_arm': True, 'arm_steps': [0, 0, signed[0], signed[1], signed[2]], 'gripper': 0},
            state=world.status_dict(), arm=arm_obs,
            front_jpeg=front_jpeg if (camera_mode == 'front' or step_i == 0) else None, front_age_s=f_age,
            gripper_jpeg=grip_jpeg, gripper_age_s=g_age, outcome={'ok': True},
        )
        total_steps += 1

    ok = lifted
    note = 'blocked:' + world.last_arm_result if blocked else 'missed'
    if ok:
        note = 'lifted'
    elif grasped:
        note = 'insufficient_motion'
    elif ridge and not blocked and total_steps == max_steps and (base or descent or world.joints['m5']):
        note = 'action_budget'
    recorder.finish_episode(success=ok, note=note)
    return ok, total_steps


def collect_sim_episodes(
    output_dir: str | Path,
    *,
    num_episodes: int = 200,
    sim_profile: str = 'sim_z70',
    categories: tuple[str, ...] = ('cloth_light', 'cloth_heavy', 'dodecahedron'),
    camera_mode: str = 'gripper',
    seed: int = 42,
    max_steps: int = 56,
    recovery: bool = False,
) -> dict[str, Any]:
    """Generate randomized scripted-expert pickup episodes in MuJoCo.

    Success measures simulated target displacement following attachment.
    Physical pose calibration and retention are separate validation steps.
    """
    rng = np.random.default_rng(seed)
    cloth_colors = ('grey', 'charcoal', 'black', 'denim', 'navy', 'beige', 'olive', 'blue', 'green', 'orange')
    primary_colors = ('yellow', 'orange', 'green', 'blue', 'purple')
    recorder = EpisodeRecorder(output_dir)
    succeeded = 0
    total_steps = 0
    per_cat: dict[str, list[int]] = {c: [0, 0] for c in categories}

    for ep_idx in range(num_episodes):
        cat = categories[ep_idx % len(categories)]
        prof = ITEM_PROFILES[cat]
        palette = cloth_colors if cat.startswith('cloth') else primary_colors
        color = palette[(ep_idx // len(categories)) % len(palette)]

        tx = float(rng.uniform(0.37, 0.43))
        ty = float(rng.uniform(-0.035, 0.035))
        obj_yaw = float(rng.uniform(0.0, math.pi)) if prof.get('require_m5_align', False) else 0.0
        size_val = prof.get('size')
        if size_val is None and 'size_range' in prof:
            sr = prof['size_range']
            size_val = (
                float(rng.uniform(*sr[0])),
                float(rng.uniform(*sr[1])),
                float(rng.uniform(*sr[2])),
            )
        half_z = float(size_val[2]) if size_val is not None else OBJECT_SIZE_M / 2
        obj: dict[str, Any] = dict(
            name='target', color=color, category=cat, x=tx, y=ty, z=half_z, yaw=obj_yaw,
            require_m5_align=bool(prof.get('require_m5_align', False)),
            cloth_seed=int(seed + ep_idx),
        )
        obj["shape"] = prof["shape"]
        if size_val is not None:
            obj['size'] = size_val

        world = SimWorld(objects=[obj], sim_profile=sim_profile, switch_blackout_s=0.0, rng_seed=seed + ep_idx)
        try:
            label = 'cloth' if cat.startswith('cloth') else cat
            verb = 'grab and tow' if prof['tow'] else 'pick up'
            task = f'{verb} the {color} {label}'
            # Independent RNG keeps scene identities stable across curricula.
            noise = np.random.default_rng([seed, ep_idx, 12])
            variant = 'normal'
            if recovery and obj['require_m5_align']:
                # Rotate assignments each palette cycle so every color sees every disturbance.
                group = ep_idx // len(categories)
                variants = ('normal', 'wrist', 'base', 'near', 'overshoot')
                variant = variants[(group + group // len(palette)) % len(variants)]
            recorder.start_episode(
                task,
                backend=sim_profile,
                metadata={
                    'category': cat, 'tow': prof['tow'], 'camera_mode': camera_mode,
                    'recovery': variant, 'scene': obj, 'collection_seed': seed, 'scene_index': ep_idx,
                    'grasp_model': 'proximity' if sim_profile == 'sim_oracle' else 'bilateral_mesh',
                    'target_xy': [round(tx, 4), round(ty, 4)], 'target_yaw_deg': round(math.degrees(obj_yaw), 1),
                    'require_m5_align': bool(prof.get('require_m5_align', False)), 'color': color,
                },
            )

            front_jpeg, _, _, _ = world.render_jpeg()
            front_age_s = 0.0

            # Keep L1 grasp policy focused purely on approach -> align -> descend -> pinch
            # (post-grasp towing runs deterministically after grasp confirmation so vx<0 never leaks pre-grasp).
            world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
            world.handle_rpc('app_arm_out_compartment', [])
            if camera_mode == 'gripper':
                world.handle_rpc('app_change_camera', {'flag': 1})

            ridge = None
            if world.deployed and world.pickup and obj['shape']=='cloth' and sim_profile=='sim_z70':
                from .ridge_expert import plan, setup
                ridge = plan(world, obj)
                if ridge:
                    # Cartesian primitives cannot be represented by the six policy outputs.
                    # Store the preparation separately, before the first labeled action.
                    import json
                    meta_path = recorder.active.root / 'meta.json'
                    meta = json.loads(meta_path.read_text())
                    meta['ridge_setup'] = dict(joint_steps=ridge[0], directions=ridge[1])
                    meta_path.write_text(json.dumps(meta, indent=2))
                    if len(ridge[0])+len(ridge[1]) >= max_steps:
                        recorder.finish_episode(success=False, note='action_budget')
                        per_cat[cat][1] += 1
                        continue
                    if not setup(world, ridge[0], ridge[1]):
                        recorder.finish_episode(success=False, note='blocked:setup')
                        per_cat[cat][1] += 1
                        continue
            if world.deployed and variant in ('wrist', 'overshoot'):
                world._apply_arm_target(dict(world.joints, m5=float(noise.integers(0, 16) * 10)))
                world._sync_kinematics()
            # The setup is unlabeled, but it still counts toward the motion budget.
            preparation = len(ridge[0])+len(ridge[1]) if ridge else 0
            ok, count = record_expert_suffix(world, obj, recorder, front_jpeg,
                                             camera_mode=camera_mode, max_steps=max_steps-preparation,
                                             variant=variant, noise=noise, ridge=ridge)
            total_steps += count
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
    parser.add_argument('--cloth-recovery', action='store_true')
    args = parser.parse_args()
    print(collect_sim_episodes(args.output, num_episodes=args.episodes, sim_profile=args.profile, seed=args.seed,
          **({'categories': ('cloth_light', 'cloth_heavy'), 'recovery': True} if args.cloth_recovery else {})))


if __name__ == '__main__':
    main()
