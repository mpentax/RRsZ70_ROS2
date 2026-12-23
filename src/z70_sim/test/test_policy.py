"""End-to-end tests for PolicyAdapter, QuantizingVlaAdapter, ReplayPolicyAdapter, and horizon eval."""
import math

from z70_driver.recorder import EpisodeRecorder
from z70_sim.policy import (
    CameraSlot,
    EmbodimentObs,
    QuantizingVlaAdapter,
    ReplayPolicyAdapter,
    evaluate_horizon,
)
from z70_sim.world import SimWorld


def _dummy_obs(t=1000.0):
    slot = CameraSlot(lens='front', mode='live', jpeg=None, age_s=0.0, usable_for=('context', 'servo'))
    return EmbodimentObs(t_obs_s=t, front=slot, gripper=slot, robot_state={}, arm_state='WORKING_POS')


def test_quantizing_vla_adapter_carries_fractional_residuals():
    step_rad = math.radians(5.0)
    # Feed 0.4 * step_rad three times -> steps should be 0, 0, then 1 (total 1.2 steps)
    adapter = QuantizingVlaAdapter(
        'pi05', 'lease-vla',
        lambda _obs: [{'dq_rad': [0.4 * step_rad, 0.0, 0.0, 0.0, 0.0]}],
        joint_step_rad=step_rad,
    )
    out = []
    for _ in range(3):
        chunk = adapter.act(_dummy_obs())
        assert chunk is not None
        out.append(chunk.steps[0].arm_steps[0])
    assert out == [0, 0, 1]


def test_record_then_replay_and_evaluate_horizon_in_sim_z70(tmp_path):
    rec = EpisodeRecorder(tmp_path)
    ep = rec.start_episode('drive_forward', backend='sim_z70')
    for _ in range(3):
        rec.record_step(
            action={'has_base': True, 'v_x': 0.2, 'omega_z': 0.0, 'duration_ms': 150},
            state={'state': 39},
            arm={'state': 'IN_ROBOT'},
        )
    rec.finish_episode(success=True)

    world = SimWorld(sim_profile='sim_z70', switch_blackout_s=0.0)
    try:
        x0 = world.pose[0]
        replay = ReplayPolicyAdapter(ep.root)
        metrics = evaluate_horizon(
            world,
            replay,
            max_steps=5,
            progress_fn=lambda w: min(1.0, max(0.0, (w.pose[0] - x0) / 0.05)),
            human_baseline_s=10.0,
        )
        assert metrics['profile'] == 'sim_z70'
        assert metrics['steps_executed'] == 3
        assert metrics['chunks_rejected'] == 0
        assert metrics['task_progress'] > 0.5
        assert world.pose[0] > x0
    finally:
        world.close()
