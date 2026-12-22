"""LeRobot-ready episode recorder for Z70 Embodiment observations and ActionChunks."""
from dataclasses import dataclass
import json
from pathlib import Path
import time
from typing import Any


@dataclass
class EpisodeHandle:
    episode_id: str
    root: Path
    task: str
    started_at_s: float
    step_count: int = 0


class EpisodeRecorder:
    """Records (observation, action, outcome) trajectories to disk without blocking control."""

    def __init__(self, root_dir: str | Path, embodiment_id: str = 'roborock.vacuum.a179'):
        self.root_dir = Path(root_dir)
        self.embodiment_id = embodiment_id
        self.active: EpisodeHandle | None = None
        self._steps_file = None

    def start_episode(self, task: str, backend: str = 'live', metadata: dict[str, Any] | None = None) -> EpisodeHandle:
        if self.active is not None:
            self.finish_episode(success=False, note='interrupted_by_new_episode')
        self.root_dir.mkdir(parents=True, exist_ok=True)
        existing = sorted(p.name for p in self.root_dir.glob('episode_*') if p.is_dir())
        next_idx = int(existing[-1].split('_')[-1]) + 1 if existing else 0
        ep_id = f'episode_{next_idx:06d}'
        ep_dir = self.root_dir / ep_id
        (ep_dir / 'frames' / 'front').mkdir(parents=True, exist_ok=True)
        (ep_dir / 'frames' / 'gripper').mkdir(parents=True, exist_ok=True)
        started = time.time()
        meta = {
            'episode_id': ep_id,
            'embodiment_id': self.embodiment_id,
            'schema': 'z70.episode.v1',
            'task': task,
            'backend': backend,
            'started_at_s': started,
            'finished_at_s': None,
            'success': None,
            'step_count': 0,
            **(metadata or {}),
        }
        (ep_dir / 'meta.json').write_text(json.dumps(meta, indent=2))
        self._steps_file = (ep_dir / 'steps.jsonl').open('a', encoding='utf-8')
        self.active = EpisodeHandle(episode_id=ep_id, root=ep_dir, task=task, started_at_s=started)
        return self.active

    def record_step(
        self,
        *,
        action: dict[str, Any],
        state: dict[str, Any] | None = None,
        arm: dict[str, Any] | None = None,
        front_jpeg: bytes | None = None,
        front_age_s: float | None = None,
        gripper_jpeg: bytes | None = None,
        gripper_age_s: float | None = None,
        outcome: dict[str, Any] | None = None,
        t_ns: int | None = None,
    ) -> int:
        if self.active is None or self._steps_file is None:
            raise RuntimeError('No active episode; call start_episode() first.')
        idx = self.active.step_count
        front_rel = None
        if front_jpeg:
            front_rel = f'frames/front/{idx:06d}.jpg'
            (self.active.root / front_rel).write_bytes(front_jpeg)
        gripper_rel = None
        if gripper_jpeg:
            gripper_rel = f'frames/gripper/{idx:06d}.jpg'
            (self.active.root / gripper_rel).write_bytes(gripper_jpeg)

        row = {
            'step_index': idx,
            't_ns': t_ns if t_ns is not None else time.time_ns(),
            'obs': {
                'state': state or {},
                'arm': arm or {},
                'cameras': {
                    'front': {'path': front_rel, 'age_s': front_age_s},
                    'gripper': {'path': gripper_rel, 'age_s': gripper_age_s},
                },
            },
            'action': action,
            'outcome': outcome,
        }
        self._steps_file.write(json.dumps(row, separators=(',', ':')) + '\n')
        self._steps_file.flush()
        self.active.step_count += 1
        return idx

    def finish_episode(self, *, success: bool, note: str = '') -> dict[str, Any] | None:
        if self.active is None:
            return None
        if self._steps_file is not None:
            self._steps_file.close()
            self._steps_file = None
        meta_path = self.active.root / 'meta.json'
        meta = json.loads(meta_path.read_text())
        meta['finished_at_s'] = time.time()
        meta['success'] = bool(success)
        meta['note'] = note
        meta['step_count'] = self.active.step_count
        meta_path.write_text(json.dumps(meta, indent=2))
        self.active = None
        return meta
