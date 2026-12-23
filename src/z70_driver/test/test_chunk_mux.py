"""Unit tests for L0 ChunkMux guard, lease arbitration, and embodiment limits."""
from pathlib import Path
from types import SimpleNamespace

from z70_driver.chunk_mux import ChunkMux, EmbodimentLimits


class FakeClock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def make_step(vx=0.0, wz=0.0, dur=100, has_base=True, arm=None, gripper=0):
    return SimpleNamespace(
        has_base=has_base,
        v_x=vx,
        omega_z=wz,
        duration_ms=dur,
        has_arm=arm is not None,
        arm_steps=arm if arm is not None else [0, 0, 0, 0, 0],
        gripper=gripper,
    )


def make_chunk(policy_id='vla', lease_id='l1', priority=2, t_obs_s=1000.0, steps=None):
    sec = int(t_obs_s)
    nsec = int(round((t_obs_s - sec) * 1e9))
    return SimpleNamespace(
        policy_id=policy_id,
        lease_id=lease_id,
        priority=priority,
        t_obs=SimpleNamespace(sec=sec, nanosec=nsec),
        dt_s=0.1,
        steps=steps if steps is not None else [make_step(vx=0.1)],
    )


def test_embodiment_yaml_loads_measured_limits():
    yaml_path = Path(__file__).resolve().parents[2] / 'z70_description/config/embodiment.yaml'
    limits = EmbodimentLimits.from_yaml(yaml_path)
    assert limits.v_x_max_stowed == 0.30
    assert limits.v_x_max_deployed == 0.12
    assert limits.pulse_min_ms == 50
    assert limits.pulse_max_ms == 250
    assert limits.lease_ttl_s == 0.50
    assert limits.max_chunk_obs_age_s == 0.40
    assert limits.max_chunk_steps == 10


def test_lease_arbitration_priority_ttl_and_stop_revocation():
    clk = FakeClock(1000.0)
    calls = []
    mux = ChunkMux(EmbodimentLimits(), lambda m, p, t: calls.append((m, p)) or True, lambda: False, clock=clk, wall_clock=clk)

    # Policy L1 acquires lease
    ok, reason = mux.submit(make_chunk('vla', 'lease-a', priority=2, t_obs_s=clk()))
    assert ok and reason == 'OK'

    # Equal-priority rival is rejected while lease is live
    ok, reason = mux.submit(make_chunk('vla2', 'lease-b', priority=2, t_obs_s=clk()))
    assert not ok and reason == 'LEASE_HELD'

    # Higher-priority teleop immediately preempts
    ok, reason = mux.submit(make_chunk('teleop', 'lease-teleop', priority=3, t_obs_s=clk()))
    assert ok and mux.active_lease is not None and mux.active_lease.policy_id == 'teleop'

    # After TTL expires, lower-priority policy can acquire again
    clk.advance(0.6)
    assert mux.active_lease is None
    ok, reason = mux.submit(make_chunk('vla2', 'lease-b', priority=2, t_obs_s=clk()))
    assert ok and mux.active_lease is not None and mux.active_lease.lease_id == 'lease-b'

    # Stop revokes lease and flushes pending steps
    mux.revoke()
    assert mux.active_lease is None
    assert mux.step_once() is False
    assert calls == []


def test_freshness_horizon_and_nan_guards():
    clk = FakeClock(1000.0)
    mux = ChunkMux(EmbodimentLimits(), lambda m, p, t: True, lambda: False, clock=clk, wall_clock=clk)

    # Stale t_obs (>400 ms) rejected
    ok, reason = mux.submit(make_chunk(t_obs_s=clk() - 0.5))
    assert not ok and reason == 'STALE_OBSERVATION'

    # Oversized horizon (>10 steps) rejected
    ok, reason = mux.submit(make_chunk(t_obs_s=clk(), steps=[make_step()] * 11))
    assert not ok and reason == 'INVALID_HORIZON'

    # Non-finite velocity rejected
    ok, reason = mux.submit(make_chunk(t_obs_s=clk(), steps=[make_step(vx=float('nan'))]))
    assert not ok and reason == 'INVALID_INPUT'


def test_mode_aware_velocity_and_pulse_clamping():
    clk = FakeClock(1000.0)
    deployed = [False]
    calls = []
    mux = ChunkMux(EmbodimentLimits(), lambda m, p, t: calls.append((m, p)) or True, lambda: deployed[0], clock=clk, wall_clock=clk)

    # Stowed: clamps to 0.30 m/s, 2.60 rad/s, 250 ms
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=[make_step(vx=1.0, wz=-5.0, dur=999)]))[0]
    assert mux.step_once() is True
    assert calls[0][0] == 'app_rc_start'
    assert calls[1][0] == 'app_rc_move'
    assert calls[1][1][0]['velocity'] == 0.30
    assert calls[1][1][0]['omega'] == -2.60
    assert calls[1][1][0]['duration'] == 250

    # Deployed: clamps tightly to 0.12 m/s, 0.80 rad/s, 50 ms min
    clk.advance(0.3)
    deployed[0] = True
    calls.clear()
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=[make_step(vx=0.5, wz=2.0, dur=10)]))[0]
    assert mux.step_once() is True
    assert calls[0][0] == 'app_rc_move'
    assert calls[0][1][0]['velocity'] == 0.12
    assert calls[0][1][0]['omega'] == 0.80
    assert calls[0][1][0]['duration'] == 50


def test_arm_step_never_retries_on_ambiguous_failure():
    clk = FakeClock(1000.0)
    calls = []

    def fail_arm(method, params, timeout_ms):
        calls.append((method, params))
        return False if method == 'app_arm_move' else True

    mux = ChunkMux(EmbodimentLimits(), fail_arm, lambda: True, clock=clk, wall_clock=clk, rc_start_settle_s=0.0)
    steps = [
        make_step(has_base=False, arm=[0, 0, 1, -1, 0]),
        make_step(has_base=False, arm=[0, 0, 0, 1, 0]),
    ]
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=steps))[0]
    assert mux.step_once() is False
    # Failed arm step encoded signed [m3=+1, m4=-1, m5=0] -> vendor [1, 2, 0], cleared remaining steps, and did NOT retry
    assert calls == [('app_arm_move', {'m': [1, 2, 0]})]
    assert mux.step_once() is False


def test_rc_to_arm_and_grip_exits_rc_and_enforces_cooldown():
    clk = FakeClock(1000.0)
    calls = []
    mux = ChunkMux(
        EmbodimentLimits(),
        lambda m, p, t: calls.append((m, p)) or True,
        lambda: True,
        clock=clk,
        wall_clock=clk,
        arm_step_cooldown_s=0.55,
        grip_cooldown_s=1.5,
        rc_start_settle_s=0.0,
    )
    steps = [
        make_step(has_base=True, vx=0.10, dur=100),
        make_step(has_base=False, arm=[0, 0, 1, 1, 0]),
        make_step(has_base=False, arm=[0, 0, 1, 0, 0]),
        make_step(has_base=False, gripper=-1),
    ]
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=steps))[0]
    assert mux.step_once() is True
    assert [c[0] for c in calls] == ['app_rc_start', 'app_rc_move']

    # Transition RC -> arm automatically exits RC (app_rc_stop + app_rc_end) before app_arm_move
    clk.advance(0.15)
    calls.clear()
    assert mux.step_once() is True
    assert calls == [('app_rc_stop', []), ('app_rc_end', []), ('app_arm_move', {'m': [1, 1, 0]})]

    # Cooldown prevents 10 Hz flooding of overlapping app_arm_move calls
    clk.advance(0.10)
    assert mux.step_once() is False

    # After cooldown elapses (renewing lease), next arm step dispatches cleanly without re-ending RC
    clk.advance(0.50)
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=steps[2:]))[0]
    calls.clear()
    assert mux.step_once() is True
    assert calls == [('app_arm_move', {'m': [1, 0, 0]})]

    # Grip step uses vendor-required {'flag': 0}
    clk.advance(0.60)
    assert mux.submit(make_chunk(t_obs_s=clk(), steps=[make_step(has_base=False, gripper=-1)]))[0]
    calls.clear()
    assert mux.step_once() is True
    assert calls == [('app_grip', {'flag': 0})]
