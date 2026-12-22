"""Tests for sim_z70 and sim_stress hardware-parity profiles in SimWorld."""
import time
import pytest

from z70_sim.world import SimWorld


def test_sim_z70_enforces_single_camera_mux_and_switch_blackout():
    world = SimWorld(sim_profile='sim_z70', switch_blackout_s=0.15)
    try:
        # Requesting gripper while front is active still returns front (single mux)
        _, cam, w, h = world.render_jpeg('gripper')
        assert cam == 'front' and (w, h) == (1600, 1200)

        # Enter pickup & deploy arm, then switch to gripper
        assert world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})[0] == 'ok'
        assert world.handle_rpc('app_arm_out_compartment', [])[0] == 'ok'
        assert world.handle_rpc('app_change_camera', {'flag': 1})[0] == 'timeout'

        # Immediately inside blackout window raises CAMERA_SWITCH_BLACKOUT
        with pytest.raises(RuntimeError, match='CAMERA_SWITCH_BLACKOUT'):
            world.render_jpeg()

        # After blackout expires, live stream returns gripper 1600x896
        time.sleep(0.18)
        _, cam2, w2, h2 = world.render_jpeg('front')
        assert cam2 == 'gripper' and (w2, h2) == (1600, 896)
    finally:
        world.close()


def test_sim_stress_injects_silent_arm_step_loss():
    world = SimWorld(sim_profile='sim_stress', step_loss_prob=1.0, switch_blackout_s=0.0, rng_seed=7)
    try:
        world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
        world.handle_rpc('app_arm_out_compartment', [])
        before = dict(world.joints)
        status, res = world.handle_rpc('app_arm_move', {'m': [1, 0, 0]})
        assert status == 'ok' and res == ['ok']
        # Step was silently dropped (emulating dead-reckoned arm stall/slip)
        assert world.joints == before
    finally:
        world.close()
