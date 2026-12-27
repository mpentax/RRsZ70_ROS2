"""Optional sim_z70 cloth pickup controls. Create a fresh instance for each pickup."""
import math
from functools import lru_cache

import numpy as np
from z70_description import arm_model as hand
from .cloth_plan import advance, approach, axial_error, route


@lru_cache(maxsize=8192)
def geometry(m3, m4, m5):
    transform = hand.hand_pose((m3, m4, m5, 90))
    xyz = transform[:3, :3] @ hand.grasp_reference() + transform[:3, 3]
    xyz[1] += .036  # calibrated sim_z70 lateral slide
    return xyz, math.atan2(transform[1, 1], transform[0, 1])


def direction(delta):
    return int(delta > 5) - int(delta < -5)


class ClothControl:
    """Use a held front view, robot odometry and current joint telemetry only for approach."""

    def __init__(self, *, hold=False, wrist=False, gate=False, front_entry=False, on_transfer=None):
        self.hold, self.wrist, self.gate = hold, wrist, gate
        self.on_transfer = on_transfer
        self.estimate = None
        self.blocked = self.wrist_changes = 0
        self.phase = 'approach'
        self.pending = False
        self.start_height = None
        self.goal = None
        self.stalls = 0
        self.previous = None
        self.route = []
        self.standoff = .13 if front_entry and wrist else 0.
        self.odometry = (0., 0., 0.)

    def base_pulse(self, command):
        """Integrate acknowledged, clamped RC pulses relative to the held front frame."""
        x, y, yaw = self.odometry
        omega = command['omega']
        seconds = command['duration'] / 1000.
        # sim_z70 calibration for the forward and asymmetric yaw responses.
        angle = omega * (.70 if omega >= 0 else .65) * seconds
        distance = command['velocity'] * .65 * seconds
        heading = yaw + angle / 2
        self.odometry = (x + distance * math.cos(heading), y + distance * math.sin(heading),
                         math.atan2(math.sin(yaw + angle), math.cos(yaw + angle)))

    def observe(self, values):
        if len(values) != 5 or not np.isfinite(values).all():
            raise ValueError('Invalid front-camera estimate')
        c, s, x, y, z = map(float, values)
        self.estimate = (math.atan2(s, c) / 2, x, y, z)
        self.confidence = math.hypot(c, s)

    @staticmethod
    def arm(step, m3, m4, m5):
        step.gripper = 0
        step.has_base = False
        step.v_x = step.omega_z = 0.
        step.arm_steps = [0, 0, m3, m4, m5]
        step.has_arm = any(step.arm_steps)

    def adjust(self, step, joints, odometry):
        if self.phase != 'approach':
            return
        m3, m4, m5 = (float(joints[k]) for k in ('m3', 'm4', 'm5'))
        jaw, axis = geometry(m3, m4, m5)
        self.start_height = float(jaw[2])
        if not (self.wrist or self.gate):
            return
        if self.estimate is None:
            raise ValueError('Cloth control requires a front-camera estimate')
        angle, x, y, z = self.estimate
        bx, by, yaw = odometry
        c, s = math.cos(yaw), math.sin(yaw)
        tx = c*(x-bx) + s*(y-by)
        ty = -s*(x-bx) + c*(y-by)
        angle -= yaw
        if self.gate and (step.gripper < 0 or self.pending):
            current = (m3,m4,m5)
            if not self.pending:
                self.pending = True
                self.goal = approach(angle,tx,ty,z)
                if self.goal and self.wrist:
                    self.route = route(angle,tx,ty,self.goal,self.standoff)
            if self.goal is None or self.confidence < .15:
                self.phase = 'blocked'
                self.blocked += 1
                self.arm(step,0,0,0)
                return
            target, ref, _ = self.goal
            if not self.wrist:
                target = (target[0],target[1],m5)
            distance = math.hypot(tx-ref[0],ty-ref[1])
            if self.standoff and not self.route and current == target and tx-ref[0] > .006:
                self.arm(step,0,0,0)
                step.has_base = True
                step.duration_ms = 250
                step.v_x = min(.08,(tx-ref[0])/(.25*.65))
                if self.previous == (current,odometry):
                    self.phase = 'blocked'
                    step.has_base = False
                    step.v_x = 0.
                self.previous = (current,odometry)
                return
            if (not self.route and current == target and distance <= .006
                    and axial_error(angle,axis) <= math.radians(22)):
                self.arm(step,0,0,0)
                step.gripper = -1
                self.pending = False
                return
            self.blocked += 1
            key = (current,odometry)
            self.stalls = self.stalls+1 if self.previous == key else 0
            self.previous = key
            if self.stalls >= 2:
                self.phase = 'blocked'
                self.arm(step,0,0,0)
                return
            if self.route:
                if m3 <= 210:
                    self.arm(step,0,0,0)
                    step.has_base = True
                    step.duration_ms = 250
                    step.v_x,step.omega_z = self.route.pop(0)
                    return
                target = 210,85,m5
            move = advance(current,target)
            self.wrist_changes += int(move[2] != step.arm_steps[4])
            self.arm(step,*move)
            return
        if self.gate and m3 >= 230 and step.has_arm and step.arm_steps[2] > 0:
            # Hold above the contact region until a real model close request.
            self.arm(step,0,0,0)
            return
        if self.wrist and not step.gripper and not step.has_base:
            goal5 = min(range(0,151,10),key=lambda j: axial_error(geometry(240,75,j)[1],angle))
            turn = direction(goal5-m5)
            self.wrist_changes += int(step.arm_steps[4] != turn)
            step.arm_steps[4] = turn
            step.has_arm = any(step.arm_steps)

    def after_step(self, step, joints, attached):
        if step.gripper >= 0 or self.phase != 'approach':
            return False
        self.pending = False
        self.phase = 'closed'
        if not (attached and self.hold):
            return False
        xyz, _ = geometry(*(joints[k] for k in ('m3', 'm4', 'm5')))
        self.phase = 'transfer' if xyz[2] - self.start_height >= .02 else 'hold_fault'
        return True
