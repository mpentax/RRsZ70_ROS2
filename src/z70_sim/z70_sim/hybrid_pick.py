"""Camera-driven hybrid pickup experiment for a stationary sim_z70 test bay.

Use a clean reference of the same floor and starting pose. Never consult the
live scene geometry in the planner. The simulator owns collision rejection
and stops the linked jaw motion at verified two-sided contact.
"""
import math

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull

from z70_description import arm_model as hand
from z70_manipulation import perception
from .ridge_expert import arm, plan
from .world import SimWorld


def _contour(image, background):
    mask = (cv2.absdiff(image, background).max(2) > 22).astype('uint8')
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours or max(map(cv2.contourArea, contours)) < 1000:
        raise ValueError('No usable garment silhouette')
    return max(contours, key=cv2.contourArea)[:, 0].astype(float)


def refine(estimate, heavy, views):
    """Fit a shared oriented box to two RGB silhouettes using front intrinsics."""
    c, s, x, y, z = estimate
    angle = math.atan2(s, c) / 2
    cam = perception.front_camera()
    signs = np.array([[u, v, h] for h in (0, 2)
                      for u, v in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    data = [(distance, _contour(image, empty)[::6]) for distance, image, empty in views]

    def project(params, distance):
        x, y, t, a, b, h = params
        c, s = math.cos(t), math.sin(t)
        points = (signs * [a, b, h]) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        rays = (points + [x+distance-hand.CAL['front_camera_x_m'], y, -cam.h/1000]) @ cam.R.T
        uv = rays[:, :2] / rays[:, 2:]
        r = (uv**2).sum(1)
        return uv * (1+cam.k1*r+cam.k2*r*r)[:, None] * cam.f + [cam.cx, cam.cy]

    def residual(params):
        distances = []
        for distance, points in data:
            projected = project(params, distance)
            hull = projected[ConvexHull(projected).vertices]
            edge = np.roll(hull, -1, axis=0) - hull
            normal = edge[:, [1, 0]] * [1, -1]
            normal /= np.linalg.norm(normal, axis=1)[:, None]
            distances.extend((points @ normal.T - (normal*hull).sum(1)).max(1))
        return np.array(distances)

    # Domain of the fixed pickup bay. Reduce the influence of folds and drape.
    bounds = ([.35, -.06, angle-.63, .016, .04, .008],
              [.45, .06, angle+.63, .075, .13, .026])
    p = np.array([x, y, angle, .055 if heavy else .031, .100 if heavy else .065, z])
    p = p.clip(*bounds)
    for scale in (6, 1.2, .65):
        p = least_squares(residual, p, bounds=bounds, loss='soft_l1' if scale > 1 else 'cauchy',
                          f_scale=scale, max_nfev=40).x
    if np.median(abs(residual(p))) > 5:
        raise ValueError('Inconsistent silhouettes')
    # Approximate subpixel boundary bias in the simulated JPEG masks (metres).
    p[5] -= .00008
    return p


def _drive(world, v, omega, seq):
    cmd = dict(velocity=v, omega=omega, duration=250, seqnum=seq)
    return world.handle_rpc('app_rc_move', [cmd])[0] == 'ok'


def _frame(world):
    jpeg, camera, *_ = world.render_jpeg()
    if camera != 'front':
        raise ValueError('Front camera required')
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def reference_views():
    """Acquire reusable empty-bay references offline, without a target."""
    empty = SimWorld(objects=[], sim_profile='sim_z70', switch_blackout_s=0.)
    try:
        empty.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
        empty.handle_rpc('app_arm_out_compartment', [])
        frames = {}
        for i in range(1, 9):
            if not _drive(empty, -.12, 0., i):
                raise RuntimeError('Reference motion failed')
            if i in (6, 8):
                frames[i] = _frame(empty)
        return frames
    finally:
        empty.close()


def predict_plan(geometry, backed_up, remaining):
    """Use a fixed generic fold pattern in an independent prediction scene."""
    x, y, angle, sx, sy, sz = geometry
    proxy = dict(name='target', shape='cloth', color='grey', size=(sx, sy, sz),
                 x=x+backed_up, y=y, z=sz, yaw=angle, cloth_seed=17, require_m5_align=True)
    predicted = SimWorld(objects=[proxy], sim_profile='sim_z70', switch_blackout_s=0.)
    try:
        predicted.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
        predicted.handle_rpc('app_arm_out_compartment', [])
        if predicted.deployed:
            return plan(predicted, proxy, budget=remaining, max_probes=70)
    finally:
        predicted.close()


def pick(world, readout, heavy, references=None, budget=56):
    """Start at the test bay origin. Pass a frozen RGB readout callable.

    The single-view ablation omits references. Contact confirmation here is
    simulated firmware feedback. This function is deliberately simulator-only.
    """
    if not isinstance(world, SimWorld) or world.sim_profile != 'sim_z70' or world.deployed:
        raise ValueError('Start with a stowed sim_z70')
    count = 0
    geometry = None

    def result(status):
        return dict(status=status, commands=count, estimate=geometry)

    jpeg, camera, *_ = world.render_jpeg()
    if camera != 'front':
        return result('camera')
    world.handle_rpc('app_pick_up_enter_exit', {'flag': 2})
    world.handle_rpc('app_arm_out_compartment', [])
    if not world.deployed:
        return result('deployment')
    estimate = readout(jpeg)
    if len(estimate) != 5 or not np.isfinite(estimate).all():
        return result('invalid_readout')
    if references is not None:
        if budget <= 8:
            return result('budget')
        views = []
        for i in range(1, 9):
            count += 1
            if not _drive(world, -.12, 0., count):
                return result('backup')
            if i in (6, 8):
                views.append((i*.0195, _frame(world), references[i]))
        try:
            geometry = refine(estimate, heavy, views)
        except ValueError:
            return result('silhouette')
    else:
        c, s, x, y, z = estimate
        geometry = (x, y, math.atan2(s, c)/2, .055 if heavy else .031,
                    .10 if heavy else .065, z)
    solution = predict_plan(geometry, count*.0195, budget-count)
    if not solution:
        return result('no_plan')
    path, pulses, _, descent, base = solution
    if count + sum(map(len, (path, pulses, base, descent))) + 1 > budget:
        return result('budget')
    for step in path:
        count += 1
        if not arm(world, step):
            return result('setup')
    for direction in pulses:
        count += 1
        world.handle_rpc('app_arm_direction_move', {'direction': direction})
        if world.last_arm_result != 'applied':
            return result('setup')
    for v, omega in base:
        count += 1
        if not _drive(world, v, omega, count):
            return result('drive')
    for step in descent:
        count += 1
        if not arm(world, step):
            return result('arm')
    count += 1
    world.handle_rpc('app_grip', {'flag': 0})
    contact = world.last_grasp.get('target', {})
    if not (world.gripped_object == 'target' and contact.get('contact') and contact.get('lift_samples')):
        return result(contact.get('reason', 'miss'))
    return result('transfer')
