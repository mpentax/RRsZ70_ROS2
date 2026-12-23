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


def _load_rgb_tensor(path: Path | None, size: int = 256, augment: bool = False) -> torch.Tensor:
    if path is None or not path.is_file():
        return torch.zeros(3, size, size, dtype=torch.float32)
    img = Image.open(path).convert('RGB').resize((size, size), Image.Resampling.BILINEAR)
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

    def __init__(self, dataset_dir: str | Path, chunk_size: int = 50, only_success: bool = True, augment: bool = True):
        self.root = Path(dataset_dir)
        self.chunk_size = int(chunk_size)
        self.augment = bool(augment)
        self.samples: list[dict[str, Any]] = []
        for ep_dir in sorted(self.root.glob('episode_*')):
            meta_path = ep_dir / 'meta.json'
            steps_path = ep_dir / 'steps.jsonl'
            if not meta_path.is_file() or not steps_path.is_file():
                continue
            meta = json.loads(meta_path.read_text())
            if only_success and not meta.get('success'):
                continue
            rows = [json.loads(line) for line in steps_path.read_text().splitlines() if line.strip()]
            if not rows:
                continue
            task = str(meta.get('task') or 'pick up the object')
            last_front: Path | None = None
            ep_actions = [_action_to_vec6(r['action']) for r in rows]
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
                    'actions': ep_actions[idx:],
                })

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
            'observation.images.camera3': torch.zeros(3, 256, 256, dtype=torch.float32),
            'action': torch.tensor(seq, dtype=torch.float32),
            'action_is_pad': torch.tensor(is_pad, dtype=torch.bool),
            'task': s['task'],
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
) -> dict[str, Any]:
    if device == 'auto':
        device = 'mps' if torch.backends.mps.is_available() else 'cuda' if torch.cuda.is_available() else 'cpu'

    t0 = time.perf_counter()
    policy = SmolVLAPolicy.from_pretrained(base_model).to(device)
    pre, post = make_pre_post_processors(
        policy.config,
        pretrained_path=base_model,
        preprocessor_overrides={'device_processor': {'device': device}},
    )

    for name, param in policy.named_parameters():
        trainable = any(k in name for k in ('lm_expert', 'action_', 'state_proj'))
        param.requires_grad = trainable
    trainable_params = [p for p in policy.parameters() if p.requires_grad]
    n_trainable = sum(p.numel() for p in trainable_params)
    n_total = sum(p.numel() for p in policy.parameters())

    ds = Z70EpisodeDataset(dataset_dir, chunk_size=policy.config.chunk_size, only_success=True, augment=augment)
    if len(ds) == 0:
        raise RuntimeError(f'No successful episodes found in {dataset_dir}')
    loader = DataLoader(ds, batch_size=min(batch_size, len(ds)), shuffle=True, drop_last=False)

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
    args = parser.parse_args()
    summary = train_smolvla(
        args.dataset,
        args.output,
        base_model=args.base_model,
        steps=args.steps,
        batch_size=args.batch_size,
        lr=args.lr,
        device=args.device,
        augment=not args.no_augment,
    )
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
