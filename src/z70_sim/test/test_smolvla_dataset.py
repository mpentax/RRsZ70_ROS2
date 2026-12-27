"""Run with the isolated roboclaw-vla Python environment."""
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

spec = importlib.util.spec_from_file_location(
    'smolvla_train', Path(__file__).resolve().parents[1] / 'z70_sim/smolvla_train.py')
trainer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trainer)


class DatasetTests(unittest.TestCase):
    def test_source_holdout(self):
        with TemporaryDirectory() as folder:
            for i, backend in enumerate(('cloth', 'cloth', 'pick')):
                ep = Path(folder) / f'episode_{i}'
                ep.mkdir()
                meta = dict(success=True, real=True, backend=backend, source='one', task=backend)
                (ep / 'meta.json').write_text(json.dumps(meta))
                (ep / 'steps.jsonl').write_text('{"action":{"gripper":1}}')
            dataset = trainer.Z70EpisodeDataset
            self.assertEqual(len(dataset(folder)), 3)
            ds = dataset(folder, holdout_sources=('cloth/one',))
            self.assertEqual(ds.excluded_episodes, {'cloth/one': 2})
            self.assertEqual([s['task'] for s in ds.samples], ['pick'])
            with self.assertRaisesRegex(ValueError, 'No eligible'):
                dataset(folder, holdout_sources=('cloth/typo',))

    def test_disturbance_splits_action_targets(self):
        with TemporaryDirectory() as folder:
            ep = Path(folder) / 'episode_000000'
            ep.mkdir()
            (ep / 'meta.json').write_text(json.dumps(dict(success=True, recovery='near')))
            rows = [dict(obs=dict(arm=dict(joints_deg=dict(m3=m))), action=dict(gripper=g))
                    for m, g in [(230, 0), (240, 0), (250, -1)]]
            (ep / 'steps.jsonl').write_text('\n'.join(map(json.dumps, rows)))
            ds = trainer.Z70EpisodeDataset(folder)
            self.assertEqual([len(s['actions']) for s in ds.samples], [1, 2, 1])
            self.assertGreater(trainer.recovery_weight(ds.samples[1]), trainer.recovery_weight(ds.samples[2]))
            self.assertGreater(trainer.recovery_weight({'actions': [[0, 0, 0, 0, -1, 0]]}), 1)

    def test_ridge_recovery_uses_recorded_disturbance(self):
        with TemporaryDirectory() as folder:
            ep = Path(folder) / 'episode_000000'
            ep.mkdir()
            meta = dict(success=True, recovery='near', ridge_setup={'directions': [1]})
            (ep / 'meta.json').write_text(json.dumps(meta))
            rows = [dict(obs=dict(arm=dict(joints_deg=dict(m3=215))), action=dict(gripper=g),
                         outcome=dict(disturbance_before_action=(i == 1)))
                    for i,g in enumerate((0, 0, -1))]
            (ep / 'steps.jsonl').write_text('\n'.join(map(json.dumps, rows)))
            ds = trainer.Z70EpisodeDataset(folder)
            self.assertEqual([len(s['actions']) for s in ds.samples], [1, 2, 1])

    def test_prediction_chunk_is_not_a_label(self):
        with self.assertRaisesRegex(ValueError, 'Chunked'):
            trainer._action_to_vec6({'steps': [{'gripper': 1}]})

    def test_camera3_uses_front_jaw_crop(self):
        import numpy as np
        from PIL import Image
        with TemporaryDirectory() as folder:
            ep = Path(folder) / 'episode_000000'
            (ep / 'frames' / 'front').mkdir(parents=True)
            # Paint the jaw-crop region white on a black background so full frame != cropped frame.
            arr = np.zeros((200, 200, 3), dtype=np.uint8)
            x0, y0, x1, y1 = trainer.FRONT_CROP_FRAC
            arr[int(y0 * 200):int(y1 * 200), int(x0 * 200):int(x1 * 200)] = 255
            Image.fromarray(arr).save(ep / 'frames' / 'front' / '000000.png')
            (ep / 'meta.json').write_text(json.dumps(dict(success=True, task='pick up the ball')))
            row = dict(
                obs=dict(arm=dict(joints_deg=dict()), cameras=dict(front=dict(path='frames/front/000000.png'))),
                action=dict(gripper=-1),
            )
            (ep / 'steps.jsonl').write_text(json.dumps(row))
            sample = trainer.Z70EpisodeDataset(folder, chunk_size=5, augment=False)[0]
            cam1 = sample['observation.images.camera1']
            cam3 = sample['observation.images.camera3']
            self.assertEqual(tuple(cam3.shape), (3, 256, 256))
            self.assertLess(float(cam1.mean()), 0.35)
            self.assertGreater(float(cam3.mean()), 0.95)

    def test_compute_dataset_stats_normalizes_small_base_actions(self):
        with TemporaryDirectory() as folder:
            ep = Path(folder) / 'episode_000000'
            ep.mkdir()
            (ep / 'meta.json').write_text(json.dumps(dict(success=True, task='pick up the ball')))
            rows = [
                dict(obs=dict(arm=dict(joints_deg=dict(m3=150, m4=45, m6=90))),
                     action=dict(has_base=True, v_x=0.20, omega_z=-0.40, gripper=0)),
                dict(obs=dict(arm=dict(joints_deg=dict(m3=250, m4=115, m6=90))),
                     action=dict(has_base=True, v_x=-0.20, omega_z=0.40, gripper=-1)),
            ]
            (ep / 'steps.jsonl').write_text('\n'.join(map(json.dumps, rows)))
            ds = trainer.Z70EpisodeDataset(folder, chunk_size=5, augment=False)
            stats = trainer.compute_dataset_stats(ds)
            self.assertAlmostEqual(float(stats['action']['std'][0]), 0.20, places=4)
            self.assertAlmostEqual(float(stats['action']['std'][1]), 0.40, places=4)
            self.assertAlmostEqual(float(stats['action']['std'][2]), 0.05, places=4)


if __name__ == '__main__':
    unittest.main()
