"""Closed-loop MuJoCo verification of the IRL-ready visual-servo bootstrap collector."""
import json
import math
from pathlib import Path

import pytest

from z70_manipulation.visual_bootstrap import (
    BootstrapConfig,
    VisualBootstrapCollector,
    solve_wrist_m5,
)
from z70_sim.world import SimWorld


class _SimBootstrapClient:
    """Thin adapter exposing the same interface as GatewayPickupClient against SimWorld."""

    def __init__(self, world: SimWorld):
        self.world = world

    def status(self):
        return self.world.status_dict()

    def arm_estimate(self):
        return {'state': 'IN_PROCESS_POS' if self.world.deployed else 'IN_ROBOT', 'joints': dict(self.world.joints)}

    def select_camera(self, camera: str):
        flag = 1 if camera == 'gripper' else 0
        self.world.handle_rpc('app_change_camera', {'flag': flag})
        return {'camera': camera}

    def frame_jpeg(self, camera: str = 'front'):
        jpeg, tag, _, _ = self.world.render_jpeg(camera)
        return jpeg, tag

    def rpc(self, method: str, params=None, timeout_ms: int = 12000):
        status, reply = self.world.handle_rpc(method, params)
        return {'dispatch': 'sent', 'response': status, 'reply': reply}

    def stop(self, scope: int = 3):
        self.world.handle_rpc('app_rc_stop', [])
        return {'ok': True}


@pytest.mark.parametrize('x,y', [(0.68, 0.0), (0.62, 0.09), (0.58, -0.07)])
def test_visual_bootstrap_picks_dodecahedron_and_records_lerobot_episode(tmp_path: Path, x: float, y: float):
    target = {'name': 'yellow', 'shape': 'dodecahedron', 'color': 'yellow', 'x': x, 'y': y, 'z': 0.033}
    world = SimWorld(objects=[target], sim_profile='sim_z70', switch_blackout_s=0.0)
    try:
        client = _SimBootstrapClient(world)
        cfg = BootstrapConfig(
            color='yellow',
            target_type='dodecahedron',
            backend='sim',
            rc_settle_s=0.0,
            deploy_settle_s=0.0,
            step_settle_s=0.0,
            grip_settle_s=0.0,
            lift_settle_s=0.0,
            release_settle_s=0.0,
            camera_switch_settle_s=0.0,
        )
        collector = VisualBootstrapCollector(client, dataset_dir=tmp_path, config=cfg, sleep=lambda _: None)

        # Dry-run inspects live camera and plans without moving the robot.
        dry = collector.run_episode(dry_run=True)
        assert dry['ok'] is True and dry['dry_run'] is True
        assert world.pose == [0.0, 0.0, 0.0]
        assert world.deployed is False

        # Live rollout aligns, descends, grasps, lifts, verifies, records, and stows.
        res = collector.run_episode(dry_run=False)
        assert res['ok'] is True, f'Pickup failed: {res}'
        assert world.deployed is False

        ep_dir = Path(res['episode_dir'])
        meta = json.loads((ep_dir / 'meta.json').read_text())
        assert meta['success'] is True
        assert meta['schema'] == 'z70.episode.v1'
        rows = [json.loads(line) for line in (ep_dir / 'steps.jsonl').read_text().splitlines()]
        assert len(rows) >= 8
        assert rows[-1]['action']['gripper'] == -1
        for row in rows:
            front_path = ep_dir / row['obs']['cameras']['front']['path']
            assert front_path.read_bytes().startswith(b'\xff\xd8')
    finally:
        world.close()


def test_visual_bootstrap_captures_gripper_frame_when_enabled(tmp_path: Path):
    target = {'name': 'yellow', 'shape': 'dodecahedron', 'color': 'yellow', 'x': 0.66, 'y': 0.02, 'z': 0.033}
    world = SimWorld(objects=[target], sim_profile='sim_z70', switch_blackout_s=0.0)
    try:
        client = _SimBootstrapClient(world)
        cfg = BootstrapConfig(
            color='yellow',
            target_type='dodecahedron',
            backend='sim',
            capture_gripper=True,
            rc_settle_s=0.0,
            deploy_settle_s=0.0,
            step_settle_s=0.0,
            grip_settle_s=0.0,
            lift_settle_s=0.0,
            release_settle_s=0.0,
            camera_switch_settle_s=0.0,
        )
        collector = VisualBootstrapCollector(client, dataset_dir=tmp_path, config=cfg, sleep=lambda _: None)
        res = collector.run_episode(dry_run=False)
        assert res['ok'] is True, f'Dual-camera pickup failed: {res}'
        ep_dir = Path(res['episode_dir'])
        rows = [json.loads(line) for line in (ep_dir / 'steps.jsonl').read_text().splitlines()]
        grip_row = rows[-1]
        assert grip_row['action']['gripper'] == -1
        grip_cam = grip_row['obs']['cameras']['gripper']['path']
        assert grip_cam is not None
        assert (ep_dir / grip_cam).read_bytes().startswith(b'\xff\xd8')
    finally:
        world.close()


def test_solve_wrist_m5_covers_all_cloth_orientations():
    for deg in range(0, 180, 15):
        m5 = solve_wrist_m5(250, 105, math.radians(deg))
        assert 0 <= m5 <= 150 and m5 % 10 == 0
