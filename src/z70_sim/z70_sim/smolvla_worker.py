"""Standalone SmolVLA inference worker (runs in ~/.venvs/roboclaw-vla, isolated from ROS).

Protocol: one JSON object per line on stdin -> one JSON object per line on stdout.
"""
import argparse
import base64
import contextlib
import io
import json
import sys
import time

import numpy as np
from PIL import Image
import torch
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy


FRONT_CROP_FRAC = (0.25, 0.35, 0.75, 0.90)


def decode_jpeg_tensor(
    b64_text: str | None,
    size: int = 256,
    crop_frac: tuple[float, float, float, float] | None = None,
) -> torch.Tensor:
    if not b64_text:
        return torch.zeros(3, size, size, dtype=torch.float32)
    raw = base64.b64decode(b64_text)
    img = Image.open(io.BytesIO(raw)).convert('RGB')
    if crop_frac is not None:
        w, h = img.size
        x0, y0, x1, y1 = crop_frac
        img = img.crop((int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h)))
    img = img.resize((size, size), Image.Resampling.BILINEAR)
    arr = np.asarray(img, dtype=np.float32) / 255.0
    return torch.from_numpy(arr).permute(2, 0, 1).contiguous()


def main() -> None:
    parser = argparse.ArgumentParser(description='Standalone SmolVLA JSONL inference worker')
    parser.add_argument('--model', default='lerobot/smolvla_base')
    parser.add_argument('--device', default='auto', choices=('auto', 'mps', 'cpu', 'cuda'))
    args = parser.parse_args()

    if args.device == 'auto':
        device = 'mps' if torch.backends.mps.is_available() else 'cuda' if torch.cuda.is_available() else 'cpu'
    else:
        device = args.device

    proto_out = sys.stdout
    t_load = time.perf_counter()
    with contextlib.redirect_stdout(sys.stderr):
        policy = SmolVLAPolicy.from_pretrained(args.model).to(device).eval()
        pre, post = make_pre_post_processors(
            policy.config,
            pretrained_path=args.model,
            preprocessor_overrides={'device_processor': {'device': device}},
        )
    load_s = time.perf_counter() - t_load
    proto_out.write(json.dumps({'ready': True, 'model': args.model, 'device': device, 'load_s': round(load_s, 3)}) + '\n')
    proto_out.flush()

    readout = None
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        req = json.loads(line)
        t0 = time.perf_counter()
        if 'seed' in req:
            torch.manual_seed(int(req['seed']))
        state_vals = [float(x) for x in (req.get('state') or [0.0] * 6)[:6]]
        state_vals += [0.0] * (6 - len(state_vals))
        n_steps = max(1, min(10, int(req.get('steps', 5))))
        front_t = decode_jpeg_tensor(req.get('front_b64'))
        front_crop_t = decode_jpeg_tensor(req.get('front_b64'), crop_frac=FRONT_CROP_FRAC)
        grip_t = decode_jpeg_tensor(req.get('gripper_b64'))
        batch = {
            'observation.state': torch.tensor(state_vals, dtype=torch.float32),
            'observation.images.camera1': front_t,
            'observation.images.camera2': grip_t,
            'observation.images.camera3': front_crop_t,
            'task': str(req.get('task') or 'pick up the object'),
        }
        inp = pre(batch)
        with torch.inference_mode():
            if req.get('front_readout'):
                path = req['front_readout']
                if readout is None or readout[0] != path:
                    with np.load(path, allow_pickle=False) as head:
                        readout = (path, head['center'], head['weights'], head['bias'])
                imgs, _ = policy.prepare_images(inp)
                feat = policy.model.vlm_with_expert.embed_image(imgs[0]).float().cpu().numpy().ravel()
                values = (feat - readout[1]) @ readout[2] + readout[3]
                proto_out.write(json.dumps({'estimate': values.tolist()}) + '\n')
                proto_out.flush()
                continue
            chunk = policy.predict_action_chunk(inp)
        actions = []
        for idx in range(min(n_steps, int(chunk.shape[1]))):
            act = post(chunk[:, idx, :]).squeeze().detach().cpu().tolist()
            actions.append([float(x) for x in act[:6]])
        if device == 'mps':
            torch.mps.synchronize()
        ms = (time.perf_counter() - t0) * 1000.0
        sys.stdout.write(json.dumps({'ok': True, 'inference_ms': round(ms, 1), 'actions': actions}) + '\n')
        sys.stdout.flush()


if __name__ == '__main__':
    main()
