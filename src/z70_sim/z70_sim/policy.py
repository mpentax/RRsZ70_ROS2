"""Pluggable PolicyAdapter interface, VLA step quantizer, episode replay, and Physical Task Horizon eval."""
from dataclasses import dataclass, field
import base64
import json
import math
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace
import time
from typing import Any, Callable

from z70_driver.chunk_mux import ChunkMux, EmbodimentLimits
from z70_driver.recorder import EpisodeRecorder


@dataclass(frozen=True)
class CameraSlot:
    lens: str
    mode: str  # live | held | switching | missing
    jpeg: bytes | None
    age_s: float
    usable_for: tuple[str, ...]  # ('context',) or ('context', 'servo')


@dataclass(frozen=True)
class EmbodimentObs:
    t_obs_s: float
    front: CameraSlot
    gripper: CameraSlot
    robot_state: dict[str, Any]
    arm_state: str
    joints_deg_est: dict[str, float] = field(default_factory=dict)


class PolicyAdapter:
    """Common interface for frontier VLMs, local/remote VLAs, teleop, and replay."""

    policy_id: str = 'policy'
    lease_id: str = 'lease-default'
    priority: int = 2

    def act(self, obs: EmbodimentObs) -> SimpleNamespace | None:
        raise NotImplementedError


class QuantizingVlaAdapter(PolicyAdapter):
    """Adapts a continuous-action VLA (π1 / π0.5 / SmolVLA) to discrete Z70 ActionChunks.

    Carries forward fractional joint-step residuals across calls so small servo
    corrections are never lost to quantization deadbands.
    """

    def __init__(
        self,
        policy_id: str,
        lease_id: str,
        predict_fn: Callable[[EmbodimentObs], list[dict[str, Any]]],
        *,
        priority: int = 2,
        joint_step_rad: float = math.radians(5.0),
        dt_s: float = 0.1,
    ):
        self.policy_id = policy_id
        self.lease_id = lease_id
        self.priority = priority
        self._predict_fn = predict_fn
        self._joint_step_rad = float(joint_step_rad)
        self._dt_s = float(dt_s)
        self._residual = [0.0] * 5

    def act(self, obs: EmbodimentObs) -> SimpleNamespace | None:
        raw_steps = self._predict_fn(obs)
        if not raw_steps:
            return None
        steps = []
        for row in raw_steps[:10]:
            dq = list(row.get('dq_rad', [0.0] * 5))[:5]
            dq += [0.0] * (5 - len(dq))
            arm_steps = [0] * 5
            for i in range(5):
                acc = self._residual[i] + float(dq[i])
                q = int(math.trunc(acc / self._joint_step_rad))
                q = max(-2, min(2, q))
                self._residual[i] = acc - q * self._joint_step_rad
                arm_steps[i] = q
            g_val = float(row.get('gripper', 0.0))
            gripper = 1 if g_val > 0.5 else -1 if g_val < -0.5 else 0
            has_base = 'v_x' in row or 'omega_z' in row
            steps.append(SimpleNamespace(
                has_base=has_base,
                v_x=float(row.get('v_x', 0.0)),
                omega_z=float(row.get('omega_z', 0.0)),
                duration_ms=int(row.get('duration_ms', int(round(self._dt_s * 1000)))),
                has_arm=any(v != 0 for v in arm_steps),
                arm_steps=arm_steps,
                gripper=gripper,
            ))
        sec = int(obs.t_obs_s)
        nsec = int(round((obs.t_obs_s - sec) * 1e9))
        return SimpleNamespace(
            policy_id=self.policy_id,
            lease_id=self.lease_id,
            priority=self.priority,
            t_obs=SimpleNamespace(sec=sec, nanosec=nsec),
            dt_s=self._dt_s,
            steps=steps,
        )


class SmolVlaSubprocessAdapter(PolicyAdapter):
    """Runs smolvla_worker.py in an isolated venv (~/.venvs/roboclaw-vla) and quantizes to Z70 ActionChunks."""

    def __init__(
        self,
        task: str,
        *,
        python_exe: str | Path = Path.home() / '.venvs/roboclaw-vla/bin/python',
        model: str = 'lerobot/smolvla_base',
        device: str = 'auto',
        lease_id: str = 'smolvla-lease',
        priority: int = 2,
        steps_per_chunk: int = 5,
        action_scale_rad: float = math.radians(5.0),
        round_arm: bool = False,
        ridge_actions: bool = False,
        inference_seed: int | None = None,
    ):
        self.policy_id = f'smolvla:{Path(model).name}'[:64]
        self.lease_id = lease_id
        self.priority = priority
        self.task = task
        self.steps_per_chunk = steps_per_chunk
        self.action_scale_rad = float(action_scale_rad)
        self.round_arm = round_arm or ridge_actions
        self.ridge_actions = ridge_actions
        self.inference_seed = inference_seed
        self.last_inference_ms: float | None = None
        self.inference_ms_history: list[float] = []
        worker_script = Path(__file__).resolve().parent / 'smolvla_worker.py'
        worker_env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        self._proc = subprocess.Popen(
            [str(python_exe), str(worker_script), '--model', model, '--device', device],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=worker_env,
        )
        assert self._proc.stdout is not None
        ready_line = self._proc.stdout.readline()
        if not ready_line:
            err = self._proc.stderr.read() if self._proc.stderr else ''
            raise RuntimeError(f'smolvla_worker failed to start: {err[-500:]}')
        self.ready_info = json.loads(ready_line)
        self._quantizer = QuantizingVlaAdapter(
            self.policy_id,
            self.lease_id,
            self._predict,
            priority=priority,
        )

    def estimate_cloth(self, front: bytes, readout: str | Path) -> list[float]:
        """Run once before the pickup, outside the chunk freshness timer."""
        request = {'front_readout': str(readout), 'front_b64': base64.b64encode(front).decode('ascii')}
        self._proc.stdin.write(json.dumps(request) + '\n')
        self._proc.stdin.flush()
        return json.loads(self._proc.stdout.readline())['estimate']

    def _predict(self, obs: EmbodimentObs) -> list[dict[str, Any]]:
        assert self._proc.stdin is not None and self._proc.stdout is not None
        joints = obs.joints_deg_est or {}
        state = [
            math.radians(float(joints.get('m1', 0.0))),
            math.radians(float(joints.get('m2', 0.0))),
            math.radians(float(joints.get('m3', 0.0))),
            math.radians(float(joints.get('m4', 0.0))),
            math.radians(float(joints.get('m5', 0.0))),
            float(joints.get('m6', 0.0)) / 90.0,
        ]
        req = {
            'task': self.task,
            'state': state,
            'steps': self.steps_per_chunk,
            'front_b64': base64.b64encode(obs.front.jpeg).decode('ascii') if obs.front.jpeg else None,
            'gripper_b64': base64.b64encode(obs.gripper.jpeg).decode('ascii') if obs.gripper.jpeg else None,
        }
        if self.inference_seed is not None:
            req['seed'] = self.inference_seed
            self.inference_seed += 1
        self._proc.stdin.write(json.dumps(req) + '\n')
        self._proc.stdin.flush()
        reply_line = self._proc.stdout.readline()
        if not reply_line:
            raise RuntimeError('smolvla_worker exited unexpectedly')
        reply = json.loads(reply_line)
        self.last_inference_ms = float(reply['inference_ms'])
        self.inference_ms_history.append(self.last_inference_ms)
        out = []
        for vec in reply['actions']:
            # Canonical 6-D Z70 action vector: [v_x, omega_z, dm3, dm4, dm5, gripper]
            # Enforce single-mode step (gripper > arm > base) matching Z70 firmware mutual exclusion.
            v_x = float(vec[0])
            omega_z = float(vec[1])
            dq = [0.0, 0.0, float(vec[2]) * self.action_scale_rad, float(vec[3]) * self.action_scale_rad, float(vec[4]) * self.action_scale_rad]
            grip = float(vec[5])
            has_arm_intent = any(abs(q) >= math.radians(2.5) for q in dq)
            if self.ridge_actions and not all(math.isfinite(v) for v in (v_x, omega_z, *dq, grip)):
                raise ValueError('Nonfinite recovery action')
            if self.ridge_actions:
                # Recovery data contains slow, simultaneous drive/turn pulses.
                # Round joints before choosing the exclusive firmware mode.
                has_arm_intent = any(abs(q) >= self.action_scale_rad / 2 for q in dq)
            if abs(grip) >= 0.5:
                out.append({'dq_rad': [0.0] * 5, 'gripper': grip})
            elif has_arm_intent:
                if self.round_arm:
                    # Signed labels describe one vendor step, including at the half-step boundary.
                    unit = self._quantizer._joint_step_rad
                    dq = [math.copysign(unit, q) if abs(q) >= self.action_scale_rad / 2 else 0.0
                          for q in dq]
                out.append({'dq_rad': dq, 'gripper': 0.0})
            elif self.ridge_actions:
                out.append(dict(dq_rad=[0.] * 5, gripper=0., duration_ms=250,
                                v_x=max(-.12, min(.12, v_x)),
                                omega_z=max(-.8, min(.8, omega_z))))
            elif abs(v_x) > 0.06 or abs(omega_z) > 0.15:
                out.append({
                    'dq_rad': [0.0] * 5,
                    'gripper': 0.0,
                    'v_x': v_x if abs(v_x) > 0.06 else 0.0,
                    'omega_z': omega_z if abs(omega_z) > 0.15 else 0.0,
                    'duration_ms': 140,
                })
            else:
                out.append({'dq_rad': [0.0] * 5, 'gripper': 0.0})
        return out

    def act(self, obs: EmbodimentObs) -> SimpleNamespace | None:
        return self._quantizer.act(obs)

    def close(self) -> None:
        if self._proc.poll() is None:
            if self._proc.stdin:
                self._proc.stdin.close()
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._proc.kill()


class ReplayPolicyAdapter(PolicyAdapter):
    """Replays an EpisodeRecorder episode through ChunkMux for sim/hardware conformance."""

    def __init__(self, episode_dir: str | Path, *, lease_id: str = 'replay-lease', priority: int = 2):
        self.policy_id = 'replay'
        self.lease_id = lease_id
        self.priority = priority
        steps_path = Path(episode_dir) / 'steps.jsonl'
        self._rows = [json.loads(line) for line in steps_path.read_text().splitlines() if line.strip()]
        self._cursor = 0

    def act(self, obs: EmbodimentObs) -> SimpleNamespace | None:
        if self._cursor >= len(self._rows):
            return None
        action = self._rows[self._cursor]['action']
        self._cursor += 1
        step = SimpleNamespace(
            has_base=bool(action.get('has_base', 'v_x' in action or 'omega_z' in action)),
            v_x=float(action.get('v_x', 0.0)),
            omega_z=float(action.get('omega_z', 0.0)),
            duration_ms=int(action.get('duration_ms', 100)),
            has_arm=bool(action.get('has_arm', False)),
            arm_steps=list(action.get('arm_steps', [0, 0, 0, 0, 0])),
            gripper=int(action.get('gripper', 0)),
        )
        sec = int(obs.t_obs_s)
        nsec = int(round((obs.t_obs_s - sec) * 1e9))
        return SimpleNamespace(
            policy_id=self.policy_id,
            lease_id=self.lease_id,
            priority=self.priority,
            t_obs=SimpleNamespace(sec=sec, nanosec=nsec),
            dt_s=0.1,
            steps=[step],
        )


def evaluate_horizon(
    world,
    policy: PolicyAdapter,
    *,
    max_steps: int = 20,
    limits: EmbodimentLimits | None = None,
    progress_fn: Callable[[Any], float] | None = None,
    human_baseline_s: float = 30.0,
    recorder: EpisodeRecorder | None = None,
    task_name: str = 'eval',
    initial_held: dict[str, tuple[bytes, float]] | None = None,
    stop_on_success: bool = False,
    steps_per_inference: int = 1,
    cloth_control=None,
) -> dict[str, Any]:
    """Run a PolicyAdapter against SimWorld through L0 ChunkMux and compute horizon metrics.

    Setting steps_per_inference > 1 executes multi-step receding-horizon chunks smoothly
    without pausing for re-inference between every step.
    """
    rejected: list[str] = []

    def dispatch(method, params, _timeout):
        ok = world.handle_rpc(method, params)[0] == 'ok'
        if ok and cloth_control and method == 'app_rc_move':
            cloth_control.base_pulse(params[0])
        return ok

    mux = ChunkMux(
        limits=limits or EmbodimentLimits(),
        dispatch_rpc=dispatch,
        is_deployed=lambda: bool(world.deployed),
        on_reject=lambda reason, _pid: rejected.append(reason),
        arm_step_cooldown_s=0.0,
        grip_cooldown_s=0.0,
        rc_start_settle_s=0.0,
        base_step_pacing_scale=0.0,
    )
    if recorder is not None:
        recorder.start_episode(task_name, backend=world.sim_profile)

    held: dict[str, tuple[bytes, float]] = dict(initial_held) if initial_held else {}
    t_start = time.monotonic()
    executed = 0

    transferred = False
    if cloth_control and getattr(world, 'pickup', None) and not world.deployed:
        cloth_control.phase = 'blocked'
        max_steps = 0
    for _ in range(max_steps):
        now = time.time()
        try:
            jpeg, active, _, _ = world.render_jpeg()
            held[active] = (jpeg, now)
        except RuntimeError:
            active = world.camera

        slots = {}
        for lens in ('front', 'gripper'):
            if lens in held:
                data, ts = held[lens]
                age = max(0.0, now - ts)
                mode = 'live' if lens == active and age < 0.5 else 'held'
                usable = ('context', 'servo') if mode == 'live' else ('context',)
                slots[lens] = CameraSlot(lens=lens, mode=mode, jpeg=data, age_s=age, usable_for=usable)
            else:
                slots[lens] = CameraSlot(lens=lens, mode='missing', jpeg=None, age_s=float('inf'), usable_for=())

        obs = EmbodimentObs(
            t_obs_s=now,
            front=slots['front'],
            gripper=slots['gripper'],
            robot_state=world.status_dict(),
            arm_state='WORKING_POS' if world.deployed else 'IN_ROBOT',
            joints_deg_est=dict(world.joints),
        )
        chunk = policy.act(obs)
        if chunk is None:
            break
        ok, _ = mux.submit(chunk)
        if not ok:
            continue
        n_exec = max(1, min(int(steps_per_inference), len(chunk.steps)))
        for sub_i in range(n_exec):
            if cloth_control:
                cloth_control.adjust(chunk.steps[sub_i], world.joints, cloth_control.odometry)
            ran = mux.step_once()
            if not ran:
                break
            executed += 1
            if cloth_control and cloth_control.phase == 'blocked':
                mux.revoke()
                transferred = True
            if cloth_control and cloth_control.after_step(
                    chunk.steps[sub_i], world.joints, world.gripped_object is not None):
                mux.revoke()
                transferred = True
                if cloth_control.phase == 'transfer' and cloth_control.on_transfer:
                    cloth_control.on_transfer()
            if recorder is not None:
                s0 = chunk.steps[sub_i]
                recorder.record_step(
                    action={
                        'policy_id': chunk.policy_id,
                        'has_base': s0.has_base,
                        'v_x': s0.v_x,
                        'omega_z': s0.omega_z,
                        'duration_ms': s0.duration_ms,
                        'has_arm': s0.has_arm,
                        'arm_steps': list(s0.arm_steps),
                        'gripper': s0.gripper,
                    },
                    state=obs.robot_state,
                    arm={'state': obs.arm_state},
                    front_jpeg=obs.front.jpeg if sub_i == 0 else None,
                    front_age_s=obs.front.age_s if math.isfinite(obs.front.age_s) else None,
                    gripper_jpeg=obs.gripper.jpeg if sub_i == 0 else None,
                    gripper_age_s=obs.gripper.age_s if math.isfinite(obs.gripper.age_s) else None,
                    outcome={'ok': True},
                )
            if transferred:
                break
            if stop_on_success and progress_fn is not None and float(progress_fn(world)) >= 1.0:
                break
        if transferred or (stop_on_success and progress_fn is not None and float(progress_fn(world)) >= 1.0):
            break

    elapsed = time.monotonic() - t_start
    progress = float(progress_fn(world)) if progress_fn is not None else (1.0 if executed > 0 else 0.0)
    if recorder is not None:
        recorder.finish_episode(success=progress >= 0.5, note=f'progress={progress:.2f}')

    return {
        'profile': world.sim_profile,
        'policy_id': policy.policy_id,
        'steps_executed': executed,
        'chunks_rejected': len(rejected),
        'elapsed_s': elapsed,
        'task_progress': progress,
        'human_baseline_s': float(human_baseline_s),
        'effective_horizon_s': progress * float(human_baseline_s),
    }
