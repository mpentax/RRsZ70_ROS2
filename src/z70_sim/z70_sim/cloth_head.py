"""Calibrate a front-camera readout using only simulated training images."""
from pathlib import Path
import argparse
import base64
import json
import numpy as np
import torch
from smolvla_worker import FRONT_CROP_FRAC, SmolVLAPolicy, make_pre_post_processors, decode_jpeg_tensor


@torch.inference_mode()
def fit(dataset, model, output, device):
    policy = SmolVLAPolicy.from_pretrained(str(model)).to(device).eval()
    pre, _ = make_pre_post_processors(policy.config, pretrained_path=str(model),
                                     preprocessor_overrides={'device_processor': {'device': device}})
    features, labels = [], []
    for ep in sorted(dataset.glob('episode_*')):
        meta = json.loads((ep / 'meta.json').read_text())
        if meta.get('collection_seed') != 12000 or meta.get('real'):
            continue
        obj = meta['scene']
        b64 = base64.b64encode((ep/'frames/front/000000.jpg').read_bytes())
        image = decode_jpeg_tensor(b64)
        crop = decode_jpeg_tensor(b64, crop_frac=FRONT_CROP_FRAC)
        batch = {'observation.images.camera1': image, 'observation.images.camera2': torch.zeros_like(image),
                 'observation.images.camera3': crop, 'observation.state': torch.zeros(6),
                 'task': meta['task']}
        images, _ = policy.prepare_images(pre(batch))
        features.append(policy.model.vlm_with_expert.embed_image(images[0]).float().cpu().numpy().ravel())
        angle = 2 * obj['yaw']
        labels.append([np.cos(angle), np.sin(angle), obj['x'], obj['y'], obj['z']])
    x, y = np.stack(features), np.asarray(labels)
    center = x.mean(0)
    x -= center
    kernel = x @ x.T
    reg = np.diag(kernel).mean() * .01
    weights = x.T @ np.linalg.solve(kernel + np.eye(len(x))*reg, y-y.mean(0))
    np.savez(output, center=center, weights=weights.astype('float32'), bias=y.mean(0))
    print('Calibrated on', len(x), 'front frames')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('dataset', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--device', default='mps')
    fit(**vars(parser.parse_args()))
