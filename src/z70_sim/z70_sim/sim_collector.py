"""Scripted Z70 expert rollout generator for sim_z70 -> EpisodeRecorder datasets."""
import argparse
import math
from pathlib import Path
from typing import Any

import numpy as np

from z70_description import arm_model as hand
from z70_description.arm_model import JOINT_STEP_DEG, LIMITS, vendor_forward
from z70_driver.recorder import EpisodeRecorder
from z70_sim.world import COLOR_RGBA, OBJECT_SIZE_M, SimWorld


def _step_toward(cur: float, target: float, deadband: float = JOINT_STEP_DEG * 0.5) -> int:
    diff = target - cur
    if diff > deadband:
        return 1
    if diff < -deadband:
        return 2  # Roborock vendor step convention: 1 = +step, 2 = -step
    return 0


def _solve_joint_targets(world: SimWorld, target_world: np.ndarray) -> tuple[float, float]:
    """Grid-search reachable (m3, m4) that minimizes jaw_world distance to target_world."""
    best_dist = float('inf')
    best_pair = (float(world.joints['m3']), float(world.joints['m4']))
    saved = dict(world.joints)
    m3_lo, m3_hi = int(LIMITS['m3'][0]), int(LIMITS['m3'][1])
    m4_lo, m4_hi = int(LIMITS['m4'][0]), int(LIMITS['m4'][1])
    try:
        for m3 in range(m3_lo, m3_hi + 1, 5):
            for m4 in range(m4_lo, m4_hi + 1, 5):
                if vendor_forward(m3, m4)[1][0] > 0.367:
                    continue
                world.joints['m3'] = float(m3)
                world.joints['m4'] = float(m4)
                try:
                    T_wh = world._world_hand_pose()
                except ValueError:
                    continue
                jaw = T_wh[:3, :3] @ hand.grasp_reference() + T_wh[:3, 3]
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
    num_episodes: int = 10,
    sim_profile: str = 'sim_z70',
    seed: int = 42,
    max_steps: int = 25,
) -> dict[str, Any]:
    """Generate randomized scripted-expert grasp episodes in MuJoCo and save via EpisodeRecorder."""
    rng = np.random.default_rng(seed)
    colors = list(COLOR_RGBA.keys())
    recorder = EpisodeRecorder(output_dir)
    succeeded = 0
    total_steps = 0

    for ep_idx in range(num_episodes):
        color = colors[ep_idx % len(colors)]
        # Sample target within Z70's front reachable grasp envelope
        tx = float(rng.uniform(0.24, 0.34))
        ty = float(rng.uniform(-0.04, 0.04))
        obj = dict(name='target', color=color, x=tx, y=ty, z=OBJECT_SIZE_M / 2)
        world = SimWorld(objects=[obj], sim_profile=sim_profile, switch_blackout_s=0.0, rng_seed=seed + ep_idx)
        try:
            task = f'pick up the {color} object'
            recorder.start_episode(task, backend=sim_profile, metadata={'target_xy': [round(tx, 4), round(ty, 4)], 'color': color})

            # Capture held front context frame before entering pickup & switching to gripper
            front_jpeg, _, _, _ = world.render_jpeg()
            front_age_s = 0.0

            world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
            world.handle_rpc('app_arm_out_compartment', [])
            world.handle_rpc('app_change_camera', {'flag': 1})

            target_pos = world._get_object_pos('target')
            goal_m3, goal_m4 = _solve_joint_targets(world, target_pos)

            grasped = False
            for step_i in range(max_steps):
                grip_jpeg, _, _, _ = world.render_jpeg()
                front_age_s += 0.1
                m3 = float(world.joints['m3'])
                m4 = float(world.joints['m4'])
                m5 = float(world.joints['m5'])
                m6 = float(world.joints['m6'])

                s3 = _step_toward(m3, goal_m3)
                s4 = _step_toward(m4, goal_m4)
                if s3 == 0 and s4 == 0:
                    # Aligned -> close gripper and check physical grasp
                    world.handle_rpc('app_grip', {})
                    grasped = world.gripped_object is not None
                    action = {
                        'policy_id': 'scripted_expert',
                        'has_base': False,
                        'has_arm': False,
                        'arm_steps': [0, 0, 0, 0, 0],
                        'gripper': -1,
                    }
                    recorder.record_step(
                        action=action,
                        state=world.status_dict(),
                        arm={'state': 'WORKING_POS', 'joints_deg': {'m3': m3, 'm4': m4, 'm5': m5, 'm6': m6}},
                        front_jpeg=front_jpeg if step_i == 0 else None,
                        front_age_s=round(front_age_s, 3),
                        gripper_jpeg=grip_jpeg,
                        gripper_age_s=0.0,
                        outcome={'ok': True, 'grasped': grasped},
                    )
                    total_steps += 1
                    break

                world.handle_rpc('app_arm_move', {'m': [s3, s4, 0]})
                signed = [1 if s == 1 else -1 if s == 2 else 0 for s in (s3, s4, 0)]
                action = {
                    'policy_id': 'scripted_expert',
                    'has_base': False,
                    'has_arm': True,
                    'arm_steps': [0, 0, signed[0], signed[1], signed[2]],
                    'gripper': 0,
                }
                recorder.record_step(
                    action=action,
                    state=world.status_dict(),
                    arm={'state': 'WORKING_POS', 'joints_deg': {'m3': m3, 'm4': m4, 'm5': m5, 'm6': m6}},
                    front_jpeg=front_jpeg if step_i == 0 else None,
                    front_age_s=round(front_age_s, 3),
                    gripper_jpeg=grip_jpeg,
                    gripper_age_s=0.0,
                    outcome={'ok': True},
                )
                total_steps += 1

            recorder.finish_episode(success=grasped, note='grasped' if grasped else 'missed')
            if grasped:
                succeeded += 1
        finally:
            world.close()

    return {
        'output_dir': str(output_dir),
        'episodes': num_episodes,
        'succeeded': succeeded,
        'total_steps': total_steps,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Collect randomized Z70 sim expert episodes')
    parser.add_argument('--output', required=True, help='Output directory for EpisodeRecorder dataset')
    parser.add_argument('--episodes', type=int, default=10)
    parser.add_argument('--profile', default='sim_z70', choices=('sim_oracle', 'sim_z70', 'sim_stress'))
    parser.add_argument('--seed', type=int, default=42)
    args = parser.parse_args()
    summary = collect_sim_episodes(args.output, num_episodes=args.episodes, sim_profile=args.profile, seed=args.seed)
    print(summary)


if __name__ == '__main__':
    main()
