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


def test_smolvla_rounding_and_seed(monkeypatch):
    import io
    import json
    from types import SimpleNamespace
    from z70_sim import policy

    reply = json.dumps(dict(inference_ms=10, actions=[
        [0, 0, .99, -.5, .49, 0], [0, 0, .49, -.49, 1.7, 0],
        [0, 0, 1, 1, 1, -.8],
    ]))
    proc = SimpleNamespace(stdin=io.StringIO(), stdout=io.StringIO('{}\n' + reply + '\n'))
    monkeypatch.setattr(policy.subprocess, 'Popen', lambda *args, **kwargs: proc)
    adapter = policy.SmolVlaSubprocessAdapter('cloth', round_arm=True, inference_seed=22)
    steps = adapter.act(_dummy_obs()).steps
    assert steps[0].arm_steps[2:] == [1, -1, 0]
    assert steps[1].arm_steps[2:] == [0, 0, 1]
    assert steps[2].gripper == -1 and not steps[2].has_arm
    assert json.loads(proc.stdin.getvalue())['seed'] == 22
    assert adapter.inference_seed == 23


def test_ridge_drive_keeps_small_components_and_duration(monkeypatch):
    import io
    import json
    from types import SimpleNamespace
    from z70_sim import policy

    reply = json.dumps(dict(inference_ms=10, actions=[
        [-.012, .08, .49, -.3, 0, 0], [.18, -1.2, 0, 0, 0, 0],
        [.1, .2, -.6, .6, 0, 0], [.1, 0, 1, 0, 0, -.9],
    ]))
    proc = SimpleNamespace(stdin=io.StringIO(), stdout=io.StringIO('{}\n' + reply + '\n'))
    monkeypatch.setattr(policy.subprocess, 'Popen', lambda *args, **kwargs: proc)
    adapter = policy.SmolVlaSubprocessAdapter('cloth', ridge_actions=True)
    drive, limited, arm, close = adapter.act(_dummy_obs()).steps
    assert (drive.v_x, drive.omega_z, drive.duration_ms) == (-.012, .08, 250)
    assert (limited.v_x, limited.omega_z) == (.12, -.8)
    assert arm.arm_steps[2:] == [-1, 1, 0] and not arm.has_base
    assert close.gripper == -1 and not close.has_base and not close.has_arm
