"""Discrete approach planning from the held camera estimate, without object truth."""
from functools import lru_cache
import math
from pathlib import Path
import numpy as np
from z70_description import arm_model as hand


@lru_cache(maxsize=1)
def jaw_clouds():
    """Read the same clearance meshes and pivots as the simulator."""
    root = hand.package_root('z70_description', Path(hand.__file__).resolve().parent.parent)
    result = []
    for side, sign, y in [('left', 1, .0106), ('right', -1, -.0101)]:
        path = root/'meshes/cad'/f'cad_jaw_{side}_clearance.stl'
        tri = np.fromfile(path, dtype='3f4,(3,3)f4,u2', offset=84)['f1']
        points = np.unique(tri.reshape(-1,3), axis=0).astype(float)
        result.append((points, sign, np.array([.0515, y, .0041])))
    return result


@lru_cache(maxsize=256)
def envelope(m3, m4, m5):
    transform = hand.hand_pose((m3, m4, m5, 90))
    transform[1,3] += .036
    ref = transform[:3,:3] @ hand.grasp_reference() + transform[:3,3]
    axis = math.atan2(transform[1,1], transform[0,1])
    tips = []
    for points, sign, pivot in jaw_clouds():
        row = []
        for angle in range(90, -1, -3):
            rot = hand.rpy([0,0,sign*math.radians(angle)*hand.CONFIG['opening_ratio']])
            down = transform[2,:3] @ rot
            tip = points[(points @ down).argmin()] @ rot.T + pivot
            row.append(transform[:3,:3] @ tip + transform[:3,3])
        tips.append(row)
    return ref, axis, np.array(tips)


def axial_error(a, b):
    return abs((a-b+math.pi/2) % math.pi - math.pi/2)


@lru_cache(maxsize=1)
def candidates():
    poses = []
    for m3, m4 in [(240,75), (240,85), (240,95), (240,105), (250,105), (250,115)]:
        for m5 in range(0,151,10):
            ref, axis, tips = envelope(m3,m4,m5)
            if tips[:,:,2].min() >= .0015:
                poses.append(((m3,m4,m5), ref, axis, tips))
    return poses


def approach(angle, x, y, z):
    """Select a nearly level pinch and the heading needed to align it.

    The image readout gives height but not local thickness. Rank narrow-edge
    grasps on thin items and the raised central fold on thicker items.
    """
    best, plan = math.inf, None
    bearing = math.atan2(y-.024, max(.05,x))
    reach = math.hypot(x,y)
    for pose, ref, axis, tips in candidates():
        if abs(ref[2]-z) > max(.022,1.6*z):
            continue
        # Let the base absorb axial error rather than driving one fingertip down.
        heading = bearing + math.remainder(angle-bearing-axis, math.pi)
        opening = tips[:,0,2]
        tip_z = tips[:,2:,2]
        vertical_split = np.max(np.abs(tip_z[0]-tip_z[1]))
        if z <= .015:
            # The terminal pads must straddle the narrow edge at the open pose.
            side = np.array([math.cos(axis), math.sin(axis)])
            span = np.abs((tips[:,0,:2]-ref[:2]) @ side)
            blocked = np.maximum(0.,np.minimum(.033-span,2*z+.002-opening)).sum()
            depth_cost = np.min(np.abs(tip_z-(2*z-.009)).sum(axis=0))
        else:
            blocked = np.maximum(0., 2*z+.002-opening).sum()
            depth_cost = np.abs(tip_z[:,-1]-2.12*z).sum()
        cost = (4*blocked + depth_cost + .65*vertical_split
                + .008*abs(heading-bearing) + .045*abs(reach-ref[0]))
        if cost < best:
            best = cost
            plan = (pose, ref, axis)
    return plan


def route(angle, x, y, plan, standoff=0.):
    """Differential-drive turn/drive/turn route in the initial robot frame."""
    _, ref, axis = plan
    yaw = math.remainder(angle-axis, math.pi)
    c,s = math.cos(yaw),math.sin(yaw)
    target = np.array([x,y])
    end = target - np.array([c*ref[0]-s*ref[1],s*ref[0]+c*ref[1]])
    end -= standoff * np.array([c,s])
    points = [end]
    # Use an outside waypoint when a straight chord would cut across the cloth.
    t = np.clip(target.dot(end)/max(1e-12,end.dot(end)),0.,1.)
    if np.linalg.norm(target-t*end) < .345:
        radial = target/np.linalg.norm(target)+(target-end)/np.linalg.norm(target-end)
        points.insert(0,target-.42*radial/np.linalg.norm(radial))
    pulses = []
    def move(value, limit, gain, turning):
        count = math.ceil(abs(value)/(.25*gain*limit))
        if count:
            speed = value/(count*.25*gain)
            pulses.extend([(0.,speed) if turning else (speed,0.)]*count)
    position = np.zeros(2)
    direction = 0.
    for point in points:
        delta = point-position
        distance = np.linalg.norm(delta)
        if distance < .0001:
            continue
        turn = math.remainder(math.atan2(delta[1],delta[0])-direction, math.pi)
        direction += turn
        move(turn,.8,.7 if turn>0 else .65,True)
        forward = delta.dot([math.cos(direction),math.sin(direction)])
        move(forward,.12,.65,False)
        position = point
    turn = math.remainder(yaw-direction,math.tau)
    move(turn,.8,.7 if turn>0 else .65,True)
    return pulses


def advance(current, target):
    """Shortest path on the vendor grid, rotating the wrist above the cloth."""
    from collections import deque
    a,b,c = current
    if target[0] >= 240 and (c!=target[2] or a < 210):
        target = (210,85,target[2])
    queue = deque([((a,b), None)])
    seen = {(a,b)}
    while queue:
        q,first = queue.popleft()
        if q == target[:2]:
            step = first or (0,0)
            return [*step,int(target[2]>c+5)-int(target[2]<c-5)]
        for da,db in ((1,0),(1,-1),(1,1),(0,-1),(0,1),(-1,0),(-1,-1),(-1,1)):
            k = q[0]+da*10,q[1]+db*10
            if k in seen or k[0] > max(a,target[0]) or k[0]<min(150,a):
                continue
            if hand.vendor_check(*k,c)!='SUCCESS' or hand.vendor_forward(*k)[1][0] > .367:
                continue
            seen.add(k)
            queue.append((k,first or (da,db)))
    return [0,0,0]
