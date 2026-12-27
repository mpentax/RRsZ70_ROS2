import json
from z70_sim.sim_collector import collect_sim_episodes


def test_cloth_recovery_ends_at_first_close(tmp_path):
    stats = collect_sim_episodes(tmp_path, num_episodes=10, categories=('cloth_light', 'cloth_heavy'),
                                 recovery=True, seed=12000)
    assert stats['succeeded'] >= 8
    check_episodes(tmp_path)


def check_episodes(tmp_path):
    variants = set()
    for episode in tmp_path.glob('episode_*'):
        meta = json.loads((episode / 'meta.json').read_text())
        variants.add(meta['recovery'])
        rows = [json.loads(line) for line in (episode / 'steps.jsonl').read_text().splitlines()]
        assert not any(r['action']['gripper'] < 0 for r in rows[:-1])
        setup = meta.get('ridge_setup', {})
        assert len(rows) + len(setup.get('joint_steps', [])) + len(setup.get('directions', [])) <= 56
        for row in rows:
            action = row['action']
            if action['has_base']:
                assert abs(action['v_x']) <= .12000001
                assert abs(action['omega_z']) <= .80000001
                assert action['duration_ms'] <= 250
        if meta['success']:
            outcome = rows[-1]['outcome']
            assert outcome['lifted'] and outcome['rise_m'] >= .02
            assert rows[-1]['action']['gripper'] == -1
            assert 0 < outcome['contact']['gap_m'] <= .0001
            assert outcome['contact']['lift_samples'] > 0
            assert set(outcome['frames']) == {'pinch', 'lift'}
            for frame in outcome['frames'].values():
                assert (episode / frame).read_bytes().startswith(b'\xff\xd8')
            if meta.get('ridge_setup') and meta['recovery'] in ('near', 'overshoot', 'base'):
                assert sum(bool(r['outcome'].get('disturbance_before_action')) for r in rows) == 1
    assert variants == {'normal', 'base', 'wrist', 'overshoot', 'near'}
