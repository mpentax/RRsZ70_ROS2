"""Fine-tune SmolVLA's flow-matching action expert on EpisodeRecorder Z70 episodes (MPS/CUDA/CPU).

Canonical 6-D Z70 VLA action space: [v_x, omega_z, dm3, dm4, dm5, gripper].
Includes visual domain randomization (brightness/contrast/saturation/noise) for sim-to-real transfer.
Runs inside ~/.venvs/roboclaw-vla/bin/python, isolated from ROS 2.
"""
import argparse
import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
from PIL import Image, ImageEnhance
import torch
from torch.utils.data import DataLoader, Dataset

from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy


# Jaw-workspace 2x zoom crop (x0, y0, x1, y1 fractions) fed into observation.images.camera3.
FRONT_CROP_FRAC = (0.25, 0.35, 0.75, 0.90)


def _load_rgb_tensor(
    path: Path | None,
    size: int = 256,
    augment: bool = False,
    crop_frac: tuple[float, float, float, float] | None = None,
) -> torch.Tensor:
    if path is None or not path.is_file():
        return torch.zeros(3, size, size, dtype=torch.float32)
    img = Image.open(path).convert('RGB')
    if crop_frac is not None:
        w, h = img.size
        x0, y0, x1, y1 = crop_frac
        img = img.crop((int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h)))
    img = img.resize((size, size), Image.Resampling.BILINEAR)
    if augment:
        img = ImageEnhance.Brightness(img).enhance(float(np.random.uniform(0.75, 1.25)))
        img = ImageEnhance.Contrast(img).enhance(float(np.random.uniform(0.80, 1.20)))
        img = ImageEnhance.Color(img).enhance(float(np.random.uniform(0.80, 1.20)))
    arr = np.asarray(img, dtype=np.float32) / 255.0
    if augment:
        noise = np.random.normal(0.0, 0.015, size=arr.shape).astype(np.float32)
        arr = np.clip(arr + noise, 0.0, 1.0)
    return torch.from_numpy(arr).permute(2, 0, 1).contiguous()


def _action_to_vec6(action: dict[str, Any]) -> list[float]:
    # [v_x (m/s), omega_z (rad/s), dm3, dm4, dm5, gripper (-1/0/+1)]
    if 'steps' in action:
        raise ValueError('Chunked rollout predictions are not executed expert actions')
    steps = list(action.get('arm_steps') or [0, 0, 0, 0, 0])[:5]
    steps += [0] * (5 - len(steps))
    v_x = float(action.get('v_x', 0.0)) if action.get('has_base') else 0.0
    omega_z = float(action.get('omega_z', 0.0)) if action.get('has_base') else 0.0
    gripper = float(action.get('gripper', 0))
    return [v_x, omega_z, float(steps[2]), float(steps[3]), float(steps[4]), gripper]


def _state_to_vec6(arm: dict[str, Any]) -> list[float]:
    j = arm.get('joints_deg') or {}
    return [
        math.radians(float(j.get('m1', 0.0))),
        math.radians(float(j.get('m2', 0.0))),
        math.radians(float(j.get('m3', 0.0))),
        math.radians(float(j.get('m4', 0.0))),
        math.radians(float(j.get('m5', 0.0))),
        float(j.get('m6', 0.0)) / 90.0,
    ]


class Z70EpisodeDataset(Dataset):
    """Loads EpisodeRecorder trajectories into SmolVLA (state, images, action_chunk) samples."""

    def __init__(self, dataset_dir: str | Path, chunk_size: int = 50, only_success: bool = True, augment: bool = True, *, holdout_sources: tuple[str, ...] = ()):
        self.root = Path(dataset_dir)
        self.chunk_size = int(chunk_size)
        self.augment = bool(augment)
        self.samples: list[dict[str, Any]] = []
        requested = set(holdout_sources)
        self.excluded_episodes = dict.fromkeys(requested, 0)
        for ep_dir in sorted(self.root.glob('episode_*')):
            meta_path = ep_dir / 'meta.json'
            steps_path = ep_dir / 'steps.jsonl'
            if not meta_path.is_file() or not steps_path.is_file():
                continue
            meta = json.loads(meta_path.read_text())
            if only_success and not meta.get('success'):
                continue
            if requested and meta.get('real'):
                if not meta.get('source') or not meta.get('backend'):
                    raise ValueError(f'Missing real demonstration identity in {meta_path}')
                source = f"{meta['backend']}/{meta['source']}"
                if source in requested:
                    self.excluded_episodes[source] += 1
                    continue
            rows = [json.loads(line) for line in steps_path.read_text().splitlines() if line.strip()]
            if not rows:
                continue
            task = str(meta.get('task') or 'pick up the object')
            last_front: Path | None = None
            ep_actions = [_action_to_vec6(r['action']) for r in rows]
            # Do not predict a future correction before its disturbance is visible.
            threshold = {'base': 190, 'near': 240, 'overshoot': 240}.get(meta.get('recovery'))
            split = len(rows)
            if meta.get('ridge_setup'):
                split = next((i for i, r in enumerate(rows)
                              if r.get('outcome', {}).get('disturbance_before_action')), len(rows))
            elif threshold is not None:
                split = next((i for i, r in enumerate(rows)
                              if r['obs']['arm']['joints_deg']['m3'] >= threshold), len(rows))
            for idx, row in enumerate(rows):
                cams = (row.get('obs') or {}).get('cameras') or {}
                f_rel = (cams.get('front') or {}).get('path')
                g_rel = (cams.get('gripper') or {}).get('path')
                if f_rel:
                    last_front = ep_dir / f_rel
                grip_path = (ep_dir / g_rel) if g_rel else None
                self.samples.append({
                    'task': task,
                    'state': _state_to_vec6((row.get('obs') or {}).get('arm') or {}),
                    'front_path': last_front,
                    'gripper_path': grip_path,
                    'actions': ep_actions[idx:split if idx < split else len(rows)],
                })

        missing = sorted(k for k, count in self.excluded_episodes.items() if not count)
        if missing:
            raise ValueError(f'No eligible real episodes for holdout sources {missing}')

    def __len__(self) -> int:
        return len(self.samples)

    def __getitem__(self, idx: int) -> dict[str, Any]:
        s = self.samples[idx]
        seq = s['actions'][: self.chunk_size]
        pad_n = self.chunk_size - len(seq)
        is_pad = [False] * len(seq) + [True] * pad_n
        if pad_n > 0:
            seq = seq + [seq[-1]] * pad_n
        return {
            'observation.state': torch.tensor(s['state'], dtype=torch.float32),
            'observation.images.camera1': _load_rgb_tensor(s['front_path'], augment=self.augment),
            'observation.images.camera2': _load_rgb_tensor(s['gripper_path'], augment=self.augment),
            'observation.images.camera3': _load_rgb_tensor(s['front_path'], augment=self.augment, crop_frac=FRONT_CROP_FRAC),
            'action': torch.tensor(seq, dtype=torch.float32),
            'action_is_pad': torch.tensor(is_pad, dtype=torch.bool),
            'task': s['task'],
        }


def recovery_weight(sample: dict[str, Any]) -> float:
    """Emphasize final adjustments with an open gripper and recovery moves."""
    actions = sample['actions']
    vx, omega, _, _, wrist, grip = actions[0]
    if grip == 0 and any(a[5] < 0 for a in actions[1:4]):
        return 2.5
    if wrist < 0 or vx or omega:
        return 2.0
    return 1.0


def compute_dataset_stats(ds: Z70EpisodeDataset, min_std: float = 0.05) -> dict[str, dict[str, torch.Tensor]]:
    """Compute per-dimension Z70 mean/std for SmolVLA state & action normalization."""
    states = torch.tensor([s['state'] for s in ds.samples], dtype=torch.float32)
    actions = torch.tensor([s['actions'][0] for s in ds.samples], dtype=torch.float32)
    return {
        'observation.state': {
            'mean': states.mean(dim=0),
            'std': torch.clamp(states.std(dim=0, unbiased=False), min=min_std),
        },
        'action': {
            'mean': actions.mean(dim=0),
            'std': torch.clamp(actions.std(dim=0, unbiased=False), min=min_std),
        },
    }


def train_smolvla(
    dataset_dir: str | Path,
    output_dir: str | Path,
    *,
    base_model: str = 'lerobot/smolvla_base',
    steps: int = 400,
    batch_size: int = 8,
    lr: float = 1e-4,
    device: str = 'auto',
    augment: bool = True,
    recovery_sampling: bool = False,
    holdout_sources: tuple[str, ...] = (),
) -> dict[str, Any]:
    if device == 'auto':
        device = 'mps' if torch.backends.mps.is_available() else 'cuda' if torch.cuda.is_available() else 'cpu'

    t0 = time.perf_counter()
    policy = SmolVLAPolicy.from_pretrained(base_model).to(device)

    for name, param in policy.named_parameters():
        trainable = any(k in name for k in ('lm_expert', 'action_', 'state_proj'))
        param.requires_grad = trainable
    trainable_params = [p for p in policy.parameters() if p.requires_grad]
    n_trainable = sum(p.numel() for p in trainable_params)
    n_total = sum(p.numel() for p in policy.parameters())

    ds = Z70EpisodeDataset(dataset_dir, chunk_size=policy.config.chunk_size, only_success=True, augment=augment,
                           holdout_sources=holdout_sources)
    if len(ds) == 0:
        raise RuntimeError(f'No successful episodes found in {dataset_dir}')
    stats = compute_dataset_stats(ds)
    pre, post = make_pre_post_processors(
        policy.config,
        dataset_stats=stats,
        preprocessor_overrides={'device_processor': {'device': device}},
    )
    sampler = None
    if recovery_sampling:
        sampler = torch.utils.data.WeightedRandomSampler(
            [recovery_weight(s) for s in ds.samples], len(ds), replacement=True)
    loader = DataLoader(ds, batch_size=min(batch_size, len(ds)), shuffle=sampler is None, sampler=sampler)

    opt = torch.optim.AdamW(trainable_params, lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, steps), eta_min=lr * 0.1)
    policy.train()
    losses: list[float] = []
    step_idx = 0
    while step_idx < steps:
        for batch in loader:
            if step_idx >= steps:
                break
            proc_batch = pre(batch)
            opt.zero_grad(set_to_none=True)
            loss, _ = policy.forward(proc_batch)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(trainable_params, 1.0)
            opt.step()
            sched.step()
            if device == 'mps':
                torch.mps.synchronize()
            val = float(loss.detach().cpu().item())
            losses.append(val)
            step_idx += 1
            if step_idx == 1 or step_idx % 25 == 0 or step_idx == steps:
                print(f'step {step_idx:03d}/{steps}: loss={val:.4f} lr={sched.get_last_lr()[0]:.2e}', flush=True)

    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    policy.eval()
    policy.save_pretrained(out_path)
    pre.save_pretrained(out_path)
    post.save_pretrained(out_path)
    elapsed = time.perf_counter() - t0
    return {
        'excluded_episodes': ds.excluded_episodes,
        'dataset_samples': len(ds),
        'device': device,
        'trainable_params': n_trainable,
        'total_params': n_total,
        'steps': len(losses),
        'loss_start': round(losses[0], 4),
        'loss_end': round(losses[-1], 4),
        'loss_min': round(min(losses), 4),
        'elapsed_s': round(elapsed, 2),
        'checkpoint_dir': str(out_path),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Fine-tune SmolVLA action expert on Z70 episodes')
    parser.add_argument('--dataset', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--base-model', default='lerobot/smolvla_base')
    parser.add_argument('--steps', type=int, default=400)
    parser.add_argument('--batch-size', type=int, default=8)
    parser.add_argument('--lr', type=float, default=1e-4)
    parser.add_argument('--device', default='auto')
    parser.add_argument('--no-augment', action='store_true')
    parser.add_argument('--holdout-source', action='append', default=[], metavar='BACKEND/SOURCE',
                        help='Exclude every copy of this real demonstration (repeatable)')
    parser.add_argument('--recovery-sampling', action='store_true')
    parser.add_argument('--seed', type=int)
    args = parser.parse_args()
    if args.seed is not None:
        np.random.seed(args.seed)
        torch.manual_seed(args.seed)
    summary = train_smolvla(
        args.dataset,
        args.output,
        base_model=args.base_model,
        steps=args.steps,
        batch_size=args.batch_size,
        lr=args.lr,
        device=args.device,
        augment=not args.no_augment,
        recovery_sampling=args.recovery_sampling,
        holdout_sources=tuple(args.holdout_source),
    )
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
