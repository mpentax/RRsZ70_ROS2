"""Offline regressions for the Z70 simulator. No ROS or robot connection."""
import math
import numpy as np
import pytest
from z70_sim.world import SimWorld


@pytest.fixture
def world():
    target = dict(name='target', shape='cloth', category='cloth_light', color='grey',
                  x=.45, y=0., z=.009, size=(.020, .065, .009),
                  yaw=math.pi/2, require_m5_align=True, cloth_seed=21)
    sim = SimWorld(objects=[target], sim_profile='sim_z70')
    try:
        sim.handle_rpc('app_arm_out_compartment', [])
        yield sim
    finally:
        sim.close()


@pytest.mark.parametrize('m4,offset,expected', [(105, 0, True), (95, 0, False), (95, .060, False), (95, .080, False)])
def test_both_jaws_must_reach_same_object(world, m4, offset, expected):
    world.joints.update(m3=250, m4=m4, m5=0)
    x, y, _ = world._jaw_world()
    world._set_object_pose('target', [x + offset, y, .009], math.pi/2)
    world._sync_kinematics()
    rest = world.model.geom_size.copy()
    before = world.data.qpos.copy()
    assert world._pinch_contact('target') is expected
    np.testing.assert_array_equal(before, world.data.qpos)
    np.testing.assert_array_equal(rest, world.model.geom_size)
    world.handle_rpc('app_grip', {'flag': 0})
    assert bool(world.gripped_object) is expected
    assert world.last_grasp['target']['contact'] is expected
    if expected:
        assert world.joints['m6'] > 0
        assert world.pickup.strain == pytest.approx(.12)
        assert world.pickup.minimum >= .0005
        assert world.model.geom('geom_obj_target').size[0] == pytest.approx(.0176)
        world.handle_rpc('app_put_down', [])
        assert world.gripped_object is None
        np.testing.assert_array_equal(rest, world.model.geom_size)
        assert world._object_half_z('target') == .009


@pytest.mark.parametrize('yaw', [0., .8, -1.5])
def test_render_and_grasp_share_wrist_frame(world, yaw):
    world.pose = [.3, -.2, yaw]
    world.joints.update(m3=230, m4=105, m5=80)
    world._sync_kinematics()
    wrist = world.data.body('arm_wrist_link')
    pose = world._world_hand_pose()
    np.testing.assert_allclose(pose[:3, 3], wrist.xpos, atol=1e-7)
    np.testing.assert_allclose(pose[:3, :3], wrist.xmat.reshape(3, 3), atol=1e-7)


@pytest.mark.parametrize('program', [True, False])
def test_reach_limit_is_atomic(world, program):
    world.joints.update(m3=230, m4=105, m5=80)
    before = world.joints.copy()
    if program:
        result = world.handle_rpc('app_start_program', {'cmd_ids': [
            {'cmd_id': 'arm_joints', 'value': [1, 1, 1], 'step': 2}]})
    else:
        result = world.handle_rpc('app_arm_move', {'m': [1, 1, 1]})
    assert result == ('ok', ['ok'])
    assert world.last_arm_result == 'reach_limit'
    assert world.joints == before
    world.handle_rpc('app_arm_move', {'m': [1, 2, 0]})
    assert world.last_arm_result == 'applied'
    assert (world.joints['m3'], world.joints['m4']) == (240, 95)


def test_rc_blocks_program_and_reset_clears_it(world):
    world.handle_rpc('app_rc_start', [])
    before = world.joints.copy()
    world.handle_rpc('app_start_program', {'cmd_ids': [
        {'cmd_id': 'arm_joints', 'value': [1, 0, 0, 2]}]})
    assert world.last_arm_result == 'rc_active'
    assert world.joints == before
    world.reset()
    assert not world.rc_active


@pytest.mark.parametrize("front", [True, False])
def test_safe_pickup_from_deployment_through_transfer(front):
    from z70_sim.cloth_plan import advance
    target = dict(name="target", size=(.020, .065, .009), x=.419, y=.023658,
                  z=.009, yaw=math.pi/2, shape="cloth", color="grey",
                  require_m5_align=True, cloth_seed=21)
    sim = SimWorld(objects=[target], sim_profile="sim_z70", switch_blackout_s=0)
    try:
        sim.handle_rpc("app_pick_up_enter_exit", {"flag": 2})
        sim.handle_rpc("app_arm_out_compartment", [])
        assert sim.deployed

        def drive(sign):
            for index in range(10):
                cmd = dict(velocity=sign*.08, omega=0., duration=250,
                           seqnum=index+1+10*(sign == 1))
                assert sim.handle_rpc("app_rc_move", [cmd])[0] == "ok"

        if front:
            drive(-1)
        for _ in range(25):
            joints = tuple(sim.joints[key] for key in ("m3", "m4", "m5"))
            if joints == (250, 105, 0):
                break
            move = advance(joints, (250, 105, 0))
            sim.handle_rpc("app_arm_move", {"m": [2 if v < 0 else v for v in move]})
            assert sim.last_arm_result == "applied"
        assert joints == (250, 105, 0)
        if front:
            drive(1)
        sim.handle_rpc("app_grip", {"flag": 0})
        assert sim.gripped_object == "target"
        assert sim._get_object_pos("target")[2] > .029
        assert sim.pickup.minimum >= .0005
        assert sim.last_grasp["target"]["lift_samples"] > 0
        assert sim.pickup.strains[0] == 0
        assert sim.pickup.strains[-1] == pytest.approx(.12)
        assert not sim.pickup.rejected
    finally:
        sim.close()


def test_foam_mesh_pinch_and_reset():
    target = dict(name="target", shape="dodecahedron", color="yellow",
                  x=.45, y=0., z=.033, yaw=0.)
    sim = SimWorld(objects=[target], sim_profile="sim_z70")
    try:
        sim.handle_rpc("app_arm_out_compartment", [])
        sim.joints.update(m3=250, m4=115, m5=0, m6=90)
        x, y, _ = sim._jaw_world()
        sim._set_object_pose("target", [x+.025, y, .033], 0.)
        sim._sync_kinematics()
        g = sim.model.geom("geom_obj_target").id
        assert sim.model.mesh("foam_0").vertnum[0] == 20
        sim.handle_rpc("app_grip", {"flag": 0})
        assert sim.gripped_object == "target"
        assert sim.model.geom_dataid[g] == sim.model.mesh("foam_12").id
        sim.reset()
        assert sim.model.geom_dataid[g] == sim.model.mesh("foam_0").id
    finally:
        sim.close()
