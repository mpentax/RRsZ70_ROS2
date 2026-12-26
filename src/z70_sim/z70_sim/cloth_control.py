"""Optional sim_z70 cloth pickup controls. Create a fresh instance for each pickup."""
import math
from functools import lru_cache

import numpy as np
from z70_description import arm_model as hand


@lru_cache(maxsize=8192)
def geometry(m3, m4, m5):
    transform = hand.hand_pose((m3, m4, m5, 90))
    xyz = transform[:3, :3] @ hand.grasp_reference() + transform[:3, 3]
    xyz[1] += .036  # calibrated sim_z70 lateral slide
    return xyz, math.atan2(transform[1, 1], transform[0, 1])


def axial_error(a, b):
    return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


def direction(delta):
    return int(delta > 5) - int(delta < -5)


class ClothControl:
    """Use a held front view, robot odometry and current joint telemetry only for approach."""

    def __init__(self, *, hold=False, wrist=False, gate=False, on_transfer=None):
        self.hold, self.wrist, self.gate = hold, wrist, gate
        self.on_transfer = on_transfer
        self.estimate = None
        self.blocked = self.wrist_changes = 0
        self.phase = 'approach'
        self.pending = False
        self.start_height = None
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
        # Pick the nearest calibrated floor reach, then solve the projected pinch axis.
        goal4 = min((95, 105), key=lambda j: abs(geometry(250, j, m5)[0][0] - tx))
        goal5 = min(range(0, 151, 10), key=lambda j: axial_error(geometry(250, goal4, j)[1], angle))
        turn = direction(goal5 - m5) if self.wrist else 0
        if self.gate and (step.gripper < 0 or self.pending):
            dx, dy = tx - jaw[0], ty - jaw[1]
            aligned = axial_error(axis, angle) <= math.radians(22)
            positioned = abs(jaw[2]-z) <= .019 and math.hypot(dx, dy) <= .052
            if aligned and positioned and self.confidence >= .15:
                self.arm(step, 0, 0, 0)
                step.gripper = -1
                self.pending = False
                return
            self.blocked += 1
            # Finish a requested pickup in single vendor steps. Recheck before each step.
            self.arm(step, direction(250-m3), direction(goal4-m4), turn)
            if abs(ty-.024) > .025 or not .38 <= tx <= .435:
                self.arm(step, 0, 0, 0)
                step.has_base = True
                step.duration_ms = 140
                if abs(ty-.024) > .025:
                    step.omega_z = max(-.5, min(.5, 5*(ty-.024)))
                else:
                    step.v_x = .14 if tx > .435 else -.10
            self.pending = step.has_arm or step.has_base
            return
        if self.wrist and not step.gripper and not step.has_base:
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
