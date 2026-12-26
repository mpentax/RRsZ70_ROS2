"""Check the scene actually submitted to each camera, including visible pixels."""
import time

import mujoco
import numpy as np
import pytest

from z70_sim.world import SimWorld


@pytest.mark.parametrize('program', [False, True])
def test_timed_deploy_and_interrupt(monkeypatch, program):
    w = SimWorld(realtime_deploy=True)
    now = 100.
    monkeypatch.setattr(time, 'monotonic', lambda: now)
    cmd = ('app_start_program', {'cmd_ids': [{'cmd_id': 'arm_out'}]}) if program else (
        'app_arm_out_compartment', [])
    try:
        w.handle_rpc(*cmd)
        for phase, lid, slide, roll, yaw, elbow, jaw in [
            (0., .060, -.0054, 87., -90., 7.65, 0.),
            (.08, .030, -.0054, 87., -90., 7.65, 0.),
            (.30, 0., -.004, 45., -90., 30., 0.),
            (.55, 0., 0., 0., -90., 42.5, 45.),
            (.79, 0., 0., 0., -45., 45., 90.),
            (.96, 0., 0., 0., 0., 45., 90.),
            (1., 0., 0., 0., 0., 45., 90.),
        ]:
            now = 100. + phase * 10.5
            assert w.status_dict()['grab_status'] == (3 if phase == 1 else 1)
            assert w.data.joint('arm_lid').qpos[0] == pytest.approx(lid)
            assert w.data.joint('shoulder_slide_y').qpos[0] == pytest.approx(slide)
            assert np.degrees(w.data.joint('shoulder_roll').qpos[0]) == pytest.approx(roll)
            assert np.degrees(w.data.joint('shoulder_yaw').qpos[0]) == pytest.approx(yaw)
            assert w.joints['m4'] == pytest.approx(elbow)
            assert w.joints['m6'] == pytest.approx(jaw)
            if phase == .30:
                w.handle_rpc(*cmd)  # retries cannot rewind the sequence
        w.handle_rpc('app_arm_in_compartment', [])
        w.handle_rpc(*cmd)
        now += 4.
        w.handle_rpc('app_arm_recover', [])
        now += 12.
        assert w.status_dict()['grab_status'] == 0 and w.deploy_phase == 0.
    finally:
        w.close()


@pytest.mark.parametrize('profile', ['sim_oracle', 'sim_z70', 'sim_stress'])
def test_camera_scene_visibility(profile):
    w = SimWorld(sim_profile=profile, switch_blackout_s=0.)
    try:
        with mujoco.Renderer(w.model, height=300, width=400) as r:
            r.enable_segmentation_rendering()
            for phase in (0., .30, .55, .79, 1.):
                w.set_deploy_phase(phase)
                np.testing.assert_allclose(w._world_hand_pose()[:3, 3],
                                           w.data.body('arm_wrist_link').xpos, atol=1e-6)
                expected = w.data.qpos.copy()
                for cam in ('front', 'gripper'):
                    w.camera = cam
                    w.render_jpeg()
                    np.testing.assert_allclose(w.data.qpos, expected, atol=1e-10)
                    assert_scene(w, r, cam)
            for opening in (0., 90.):
                w.joints.update(m3=250., m4=95., m6=opening)
                w.camera = 'front'
                w.render_jpeg()
                seen = assert_scene(w, r, 'front')
                assert {'hand_visual', 'jaw_left_visual', 'jaw_right_visual',
                        'link2_visual', 'm68_border', 'm68_black'} <= seen
    finally:
        w.close()


def assert_scene(w, r, camera):
    actual = getattr(w, '_renderer_' + camera).scene
    submitted = {g.objid for g in actual.geoms[:actual.ngeom]
                 if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.rgba[3] > 0}
    assert submitted == set(range(w.model.ngeom))
    r.update_scene(w.data, camera=camera, scene_option=w.scn_option)
    ids = np.unique(r.render()[:, :, 0])
    seen = {w.model.geom(int(i)).name for i in ids if i >= 0}
    if (camera == 'front' and not w.deployed) or (camera == 'gripper' and w.deployed):
        assert {'geom_obj_yellow', 'geom_obj_blue', 'geom_obj_purple'} <= seen
    return seen


def test_no_line_of_sight_through_arm_bay():
    w = SimWorld()
    try:
        cam = mujoco.MjvCamera()
        mujoco.mjv_defaultFreeCamera(w.model, cam)
        cam.lookat[:] = (.096, 0., .05)
        cam.azimuth, cam.elevation, cam.distance = 90., -90., .6
        with mujoco.Renderer(w.model, height=400, width=400) as r:
            r.enable_segmentation_rendering()
            y, x = np.ogrid[:400, :400]
            interior = (x - 200)**2 + (y - 200)**2 < 113**2
            for phase in (0., .16, .3, .55, 1.):
                w.set_deploy_phase(phase)
                r.update_scene(w.data, camera=cam)
                ids = r.render()[:, :, 0][interior]
                assert w.model.geom('floor').id not in ids
                assert -1 not in ids

            # The studio view used to see the room through the side of the bay.
            cam.lookat[:] = (.11, 0., .12)
            cam.azimuth, cam.elevation, cam.distance = 126., -27., .82
            w.set_deploy_phase(0.)
            r.update_scene(w.data, camera=cam)
            slot = r.render()[190:202, 194:212, 0]
            assert w.model.geom('floor').id not in slot
            assert w.model.geom('lid_base_visual').id in slot
            assert w.model.geom('lid_visual').id in slot

            # Occlusion must be physical. The CAD parts remain in the scene.
            arm = {w.model.geom(n + '_visual').id for n in
                   ('shoulder_mount', 'hand', 'link1', 'link2', 'jaw_left', 'jaw_right')}
            cam.lookat[:] = (.135, 0., .084)
            cam.distance = .50
            for azimuth, elevation in ((18, -24), (0, -89.99), (90, -35), (-90, -35), (180, -35)):
                cam.azimuth, cam.elevation = azimuth, elevation
                r.update_scene(w.data, camera=cam)
                assert arm.isdisjoint(np.unique(r.render()[:, :, 0]))
    finally:
        w.close()

def mesh_vertices(w, name):
    geom = w.model.geom(name + '_visual')
    mesh = w.model.mesh(int(geom.dataid[0]))
    start = int(mesh.vertadr[0])
    local = w.model.mesh_vert[start:start + int(mesh.vertnum[0])]
    frame = w.data.geom(geom.id)
    return local @ frame.xmat.reshape(3, 3).T + frame.xpos


@pytest.mark.parametrize('profile', ['sim_oracle', 'sim_z70', 'sim_stress'])
def test_folded_mesh_fits_bay_and_clears_lip(profile):
    w = SimWorld(sim_profile=profile)
    try:
        rail = mesh_vertices(w, 'lid_base')
        parts = ['shoulder_mount', 'link1', 'link2', 'hand', 'jaw_left', 'jaw_right']
        for phase in np.linspace(0., .16, 9):
            w.set_deploy_phase(phase)
            vertices = np.concatenate([mesh_vertices(w, n) for n in parts])
            assert vertices[:, 1].min() > -.120
            assert vertices[:, 1].max() < .111
            assert vertices[:, 2].max() < mesh_vertices(w, 'lid')[:, 2].min()
            assert vertices[:, 2].min() > .015
            np.testing.assert_allclose(mesh_vertices(w, 'lid_base'), rail)
        # Below the upper rim the opening narrows at the wheel arches.
        for phase in np.linspace(.16, .26, 101):
            w.set_deploy_phase(phase)
            elbow = mesh_vertices(w, 'link2')
            below = elbow[elbow[:, 2] < .078]
            assert np.all(below[:, 1] < .1104)
            assert np.all(below[:, 0] > .1189)
            assert np.all(below[below[:, 1] < .0735, 0] < .1708)
    finally:
        w.close()
