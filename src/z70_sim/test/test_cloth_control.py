import math
from types import SimpleNamespace

import pytest

from z70_sim.cloth_control import ClothControl, axial_error, geometry
from z70_sim.policy import QuantizingVlaAdapter, evaluate_horizon


def request(grip=0):
    return SimpleNamespace(gripper=grip, arm_steps=[0]*5, has_arm=False,
                           has_base=False, v_x=0., omega_z=0., duration_ms=100)


def observe(controller, target=70):
    point, angle = geometry(250, 95, target)
    controller.observe([math.cos(2*angle), math.sin(2*angle), *point])


def test_wrist_moves_both_ways_and_tracks_odometry():
    ctl = ClothControl(wrist=True)
    observe(ctl)
    for current, expected in ((110, -1), (30, 1), (70, 0)):
        step = request()
        ctl.adjust(step, dict(m3=250, m4=95, m5=current), (0., 0., 0.))
        assert step.arm_steps == [0, 0, 0, 0, expected]
    assert axial_error(0., math.pi) == pytest.approx(0.)
    step = request()
    ctl.adjust(step, dict(m3=250, m4=95, m5=70), (0., 0., .6))
    assert step.arm_steps[-1] != 0


def test_gate_rechecks_each_discrete_move_and_never_closes_blind():
    ctl = ClothControl(gate=True, wrist=True)
    with pytest.raises(ValueError):
        ctl.observe([math.nan]*5)
    observe(ctl)
    step = request(-1)
    ctl.adjust(step, dict(m3=240, m4=95, m5=120), (0., 0., 0.))
    assert step.gripper == 0 and step.has_arm and ctl.pending
    target, ref, axis = ctl.goal
    assert ctl.route
    ctl.route.clear()
    ctl.observe([math.cos(2*axis), math.sin(2*axis), *ref])
    step = request()
    ctl.adjust(step, dict(zip(('m3','m4','m5'),target)), (0., 0., 0.))
    assert step.gripper == -1 and not step.has_arm and not ctl.pending
    ctl.observe([0, 0, .4, .024, .012])
    step = request(-1)
    ctl.adjust(step, dict(m3=250, m4=95, m5=70), (0., 0., 0.))
    assert step.gripper == 0


def test_gate_does_not_rotate_when_wrist_disabled():
    ctl = ClothControl(gate=True)
    observe(ctl)
    step = request(-1)
    ctl.adjust(step, dict(m3=250, m4=95, m5=0), (0., 0., 0.))
    assert step.gripper == step.arm_steps[4] == 0


@pytest.mark.parametrize('attached,lift,phase,steps', [
    (True, True, 'transfer', 1), (True, False, 'hold_fault', 1), (False, False, 'closed', 2)])
def test_cancel_inside_chunk_and_handoff_only_after_verified_lift(attached, lift, phase, steps):
    calls = []
    world = SimpleNamespace(pose=(0., 0., 0.), deployed=True, sim_profile='sim_z70',
                            joints=dict(m3=250, m4=95, m5=70, m6=90), gripped_object=None,
                            render_jpeg=lambda: (b'', 'gripper', 0, 0), status_dict=lambda: {})
    def rpc(method, params):
        calls.append(method)
        if method == 'app_grip':
            world.gripped_object = 'target' if attached else None
            if lift:
                world.joints.update(m3=150, m4=75, m5=0)
        return 'ok', []
    world.handle_rpc = rpc
    ctl = ClothControl(hold=True, on_transfer=lambda: calls.append('handoff'))
    policy = QuantizingVlaAdapter('test', 'lease', lambda obs: [{'gripper': -1}, {'gripper': 1}])
    result = evaluate_horizon(world, policy, cloth_control=ctl, max_steps=1, steps_per_inference=2)
    assert result['steps_executed'] == steps and ctl.phase == phase
    assert ('handoff' in calls) == (attached and lift)
    assert ('app_open_gripper' in calls) == (not attached)


def test_dead_reckoning_for_mixed_rc_pulses():
    ctl = ClothControl()
    ctl.base_pulse(dict(velocity=.1, omega=0., duration=200))
    ctl.base_pulse(dict(velocity=0., omega=-.3, duration=100))
    ctl.base_pulse(dict(velocity=0., omega=.3, duration=100))
    assert ctl.odometry == pytest.approx((.013, 0., .0015))
