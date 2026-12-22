"""Unit tests for LeRobot-ready EpisodeRecorder."""
import json

from z70_driver.recorder import EpisodeRecorder


def test_episode_recorder_writes_manifest_frames_and_jsonl(tmp_path):
    rec = EpisodeRecorder(tmp_path)
    ep = rec.start_episode('pick_red_sock', backend='sim_z70')
    assert ep.episode_id == 'episode_000000'

    idx0 = rec.record_step(
        action={'policy_id': 'teleop', 'priority': 3, 'v_x': 0.15, 'omega_z': 0.0, 'duration_ms': 100},
        state={'state': 39, 'battery': 95},
        arm={'state': 'WORKING_POS', 'steps_since_anchor': 3},
        front_jpeg=b'\xff\xd8FRONT0\xff\xd9',
        front_age_s=2.4,
        gripper_jpeg=b'\xff\xd8GRIP0\xff\xd9',
        gripper_age_s=0.05,
        outcome={'ok': True},
    )
    assert idx0 == 0
    meta = rec.finish_episode(success=True, note='clean grasp')
    assert meta is not None and meta['step_count'] == 1 and meta['success'] is True

    rows = [json.loads(line) for line in (ep.root / 'steps.jsonl').read_text().splitlines()]
    assert len(rows) == 1
    assert rows[0]['obs']['cameras']['front'] == {'path': 'frames/front/000000.jpg', 'age_s': 2.4}
    assert rows[0]['obs']['cameras']['gripper'] == {'path': 'frames/gripper/000000.jpg', 'age_s': 0.05}
    assert (ep.root / 'frames/front/000000.jpg').read_bytes() == b'\xff\xd8FRONT0\xff\xd9'
    assert (ep.root / 'frames/gripper/000000.jpg').read_bytes() == b'\xff\xd8GRIP0\xff\xd9'

    # Second episode increments sequence
    ep2 = rec.start_episode('pick_blue_sock', backend='live')
    assert ep2.episode_id == 'episode_000001'
    rec.finish_episode(success=False, note='slip')
