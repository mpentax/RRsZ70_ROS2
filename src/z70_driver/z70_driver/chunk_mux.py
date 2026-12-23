"""L0 Guard, control lease arbitration, and ActionChunk execution for z70_driver."""
from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time
import yaml


@dataclass(frozen=True)
class EmbodimentLimits:
    v_x_max_stowed: float = 0.30
    omega_z_max_stowed: float = 2.60
    v_x_max_deployed: float = 0.12
    omega_z_max_deployed: float = 0.80
    pulse_min_ms: int = 50
    pulse_max_ms: int = 250
    lease_ttl_s: float = 0.50
    max_chunk_obs_age_s: float = 0.40
    max_chunk_steps: int = 10

    @classmethod
    def from_yaml(cls, path: str | Path | None) -> 'EmbodimentLimits':
        if not path or not Path(path).is_file():
            return cls()
        raw = yaml.safe_load(Path(path).read_text()) or {}
        base = raw.get('base') or {}
        vel = base.get('velocity_limits') or {}
        stowed = vel.get('stowed') or {}
        deployed = vel.get('deployed') or {}
        pulse = base.get('pulse_duration_ms') or {}
        rt = raw.get('runtime') or {}
        return cls(
            v_x_max_stowed=float(stowed.get('v_x_max_m_s', cls.v_x_max_stowed)),
            omega_z_max_stowed=float(stowed.get('omega_z_max_rad_s', cls.omega_z_max_stowed)),
            v_x_max_deployed=float(deployed.get('v_x_max_m_s', cls.v_x_max_deployed)),
            omega_z_max_deployed=float(deployed.get('omega_z_max_rad_s', cls.omega_z_max_deployed)),
            pulse_min_ms=int(pulse.get('min', cls.pulse_min_ms)),
            pulse_max_ms=int(pulse.get('max', cls.pulse_max_ms)),
            lease_ttl_s=float(rt.get('lease_ttl_ms', 500)) / 1000.0,
            max_chunk_obs_age_s=float(rt.get('max_chunk_obs_age_ms', 400)) / 1000.0,
            max_chunk_steps=int(rt.get('chunk_horizon_max_steps', cls.max_chunk_steps)),
        )


@dataclass
class ActiveLease:
    policy_id: str
    lease_id: str
    priority: int
    expires_at: float


class ChunkMux:
    """L0 guard + single-holder lease arbiter + non-retrying chunk executor."""

    def __init__(
        self,
        limits: EmbodimentLimits,
        dispatch_rpc,
        is_deployed,
        can_dispatch=lambda: True,
        clock=time.monotonic,
        wall_clock=time.time,
        on_reject=None,
        arm_step_cooldown_s: float = 0.55,
        grip_cooldown_s: float = 1.5,
        rc_start_settle_s: float = 0.35,
        base_step_pacing_scale: float = 0.85,
    ):
        self.limits = limits
        self._dispatch_rpc = dispatch_rpc
        self._is_deployed = is_deployed
        self._can_dispatch = can_dispatch
        self._clock = clock
        self._wall_clock = wall_clock
        self._on_reject = on_reject
        self._arm_step_cooldown_s = float(arm_step_cooldown_s)
        self._grip_cooldown_s = float(grip_cooldown_s)
        self._rc_start_settle_s = float(rc_start_settle_s)
        self._base_step_pacing_scale = float(base_step_pacing_scale)
        self._lock = threading.RLock()
        self._lease: ActiveLease | None = None
        self._pending_steps: list = []
        self._generation = 0
        self._rc_seq = 0
        self._rc_active = False
        self._next_dispatch_at = 0.0

    def _reject(self, reason: str, policy_id: str = '') -> tuple[bool, str]:
        if self._on_reject:
            self._on_reject(reason, policy_id)
        return False, reason

    @property
    def active_lease(self) -> ActiveLease | None:
        with self._lock:
            if self._lease is not None and self._clock() >= self._lease.expires_at:
                self._lease = None
            return self._lease

    def revoke(self) -> None:
        """Immediate stop/takeover revocation: clears lease and drops all buffered steps."""
        with self._lock:
            self._generation += 1
            self._lease = None
            self._pending_steps.clear()
            self._rc_active = False
            self._next_dispatch_at = 0.0

    def submit(self, chunk) -> tuple[bool, str]:
        """Validate, arbitrate lease, and buffer latest chunk (latest-wins)."""
        policy_id = str(getattr(chunk, 'policy_id', '') or '')
        lease_id = str(getattr(chunk, 'lease_id', '') or '')
        priority = int(getattr(chunk, 'priority', 0))
        steps = list(getattr(chunk, 'steps', []) or [])

        if not self._can_dispatch():
            return self._reject('SESSION_STOPPED', policy_id)
        if not policy_id or not lease_id or priority < 1:
            return self._reject('INVALID_LEASE', policy_id)
        if not steps or len(steps) > self.limits.max_chunk_steps:
            return self._reject('INVALID_HORIZON', policy_id)

        t_obs = getattr(chunk, 't_obs', None)
        if t_obs is not None:
            obs_s = float(getattr(t_obs, 'sec', 0)) + float(getattr(t_obs, 'nanosec', 0)) / 1e9
            if obs_s > 0.0:
                age = self._wall_clock() - obs_s
                if age < -0.5 or age > self.limits.max_chunk_obs_age_s:
                    return self._reject('STALE_OBSERVATION', policy_id)

        for step in steps:
            if getattr(step, 'has_base', False):
                vx = float(getattr(step, 'v_x', 0.0))
                wz = float(getattr(step, 'omega_z', 0.0))
                if not (math.isfinite(vx) and math.isfinite(wz)):
                    return self._reject('INVALID_INPUT', policy_id)

        now = self._clock()
        with self._lock:
            if self._lease is not None and now >= self._lease.expires_at:
                self._lease = None
            if self._lease is not None and self._lease.lease_id != lease_id:
                if priority <= self._lease.priority:
                    return self._reject('LEASE_HELD', policy_id)
                self._generation += 1
            self._lease = ActiveLease(
                policy_id=policy_id,
                lease_id=lease_id,
                priority=priority,
                expires_at=now + self.limits.lease_ttl_s,
            )
            self._pending_steps = steps
            return True, 'OK'

    def clamp_base(self, v_x: float, omega_z: float, duration_ms: int) -> tuple[float, float, int]:
        deployed = bool(self._is_deployed())
        v_max = self.limits.v_x_max_deployed if deployed else self.limits.v_x_max_stowed
        w_max = self.limits.omega_z_max_deployed if deployed else self.limits.omega_z_max_stowed
        vx = max(-v_max, min(v_max, float(v_x)))
        wz = max(-w_max, min(w_max, float(omega_z)))
        dur = max(self.limits.pulse_min_ms, min(self.limits.pulse_max_ms, int(duration_ms)))
        return vx, wz, dur

    def _exit_rc_if_active(self, gen: int) -> bool:
        """Cleanly exit Roborock RC drive mode before dispatching arm/grip commands."""
        with self._lock:
            if gen != self._generation:
                return False
            if not self._rc_active:
                return True
            self._rc_active = False
        self._dispatch_rpc('app_rc_stop', [], 2000)
        self._dispatch_rpc('app_rc_end', [], 2000)
        return True

    def step_once(self) -> bool:
        """Pop and execute one hardware-paced step if a valid lease and buffered step exist.

        Enforces Roborock Z70 firmware mode rules:
        - Base RC and arm/grip modes are mutually exclusive: transitioning RC -> arm/grip
          automatically sends app_rc_stop + app_rc_end so firmware never locks out arm moves.
        - Non-blocking cooldown pacing prevents flooding firmware with overlapping arm steps.
        - app_grip uses vendor-required {'flag': 0}.
        """
        now = self._clock()
        with self._lock:
            if not self._can_dispatch():
                self._pending_steps.clear()
                return False
            if self._lease is None or now >= self._lease.expires_at:
                self._lease = None
                self._pending_steps.clear()
                return False
            if not self._pending_steps or now < self._next_dispatch_at:
                return False
            step = self._pending_steps.pop(0)
            gen = self._generation

        gripper = int(getattr(step, 'gripper', 0))
        has_arm = bool(getattr(step, 'has_arm', False))
        vec = [int(x) for x in list(getattr(step, 'arm_steps', [0, 0, 0, 0, 0]))[:5]]
        vec += [0] * (5 - len(vec))
        arm_nonzero = has_arm and any(v != 0 for v in vec)
        has_base = bool(getattr(step, 'has_base', False))

        # Mode priority per step: gripper > arm > base (Z70 firmware cannot execute RC + arm simultaneously).
        if gripper != 0:
            if not self._exit_rc_if_active(gen):
                return False
            if gripper > 0:
                self._dispatch_rpc('app_open_gripper', {}, 3000)
            else:
                self._dispatch_rpc('app_grip', {'flag': 0}, 3000)
            with self._lock:
                self._next_dispatch_at = self._clock() + self._grip_cooldown_s
            return True

        if arm_nonzero:
            if not self._exit_rc_if_active(gen):
                return False
            # Encode signed steps (+1 -> 1, -1 -> 2, 0 -> 0) for Roborock app_arm_move.
            # Canonical 5-slot layout is [m1, m2, m3, m4, m5]; 3-slot vendor RPC is [m3, m4, m5].
            enc = lambda v: 1 if v > 0 else 2 if v < 0 else 0
            if vec[0] == 0 and vec[1] == 0:
                payload = {'m': [enc(vec[2]), enc(vec[3]), enc(vec[4])]}
            else:
                payload = {'m': [enc(v) for v in vec]}
            # Non-idempotent: single dispatch, never auto-retry on timeout/error.
            outcome = self._dispatch_rpc('app_arm_move', payload, 3000)
            if outcome is not None and not outcome:
                with self._lock:
                    self._pending_steps.clear()
                return False
            with self._lock:
                self._next_dispatch_at = self._clock() + self._arm_step_cooldown_s
            return True

        if has_base:
            vx, wz, dur = self.clamp_base(step.v_x, step.omega_z, step.duration_ms)
            with self._lock:
                if gen != self._generation:
                    return False
                if not self._rc_active:
                    self._rc_active = True
                    need_start = True
                else:
                    need_start = False
                self._rc_seq = (self._rc_seq % 65535) + 1
                seq = self._rc_seq
            if need_start:
                self._dispatch_rpc('app_rc_start', [], 2000)
                if self._rc_start_settle_s > 0.0:
                    time.sleep(self._rc_start_settle_s)
            self._dispatch_rpc('app_rc_move', [{'velocity': vx, 'omega': wz, 'duration': dur, 'seqnum': seq}], 2000)
            with self._lock:
                self._next_dispatch_at = self._clock() + (dur / 1000.0) * self._base_step_pacing_scale
            return True

        return True
