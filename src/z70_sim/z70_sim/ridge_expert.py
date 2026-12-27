"""Offline privileged expert for picking a raised ridge in a folded garment."""
import copy
import math
from functools import lru_cache

import numpy as np
from z70_description import arm_model as hand
from .cloth_plan import jaw_clouds, route
from .pickup_geometry import PickupGeometry


def valid(a, b):
    return hand.vendor_check(a,b,0) == 'SUCCESS' and hand.vendor_forward(a,b)[1][0] <= .367


@lru_cache(maxsize=1)
def candidates():
    """Offset the joint grid with up to three Cartesian commands above the table."""
    points, _, pivot = jaw_clouds()[0]
    rot = hand.rpy([0,0,math.radians(10)*hand.CONFIG['opening_ratio']])
    vertices = points @ rot.T + pivot
    seen = set()
    result = []
    for pulses in ((1,), (2,), (3,), (4,), (1,1), (2,2), (3,3), (4,4),
                   (1,3), (1,4), (2,3), (2,4), (1,3,3), (2,3,3), (1,4,4), (2,4,4), (1,1,3), (1,1,4), (2,2,3), (2,2,4)):
        for a in range(150,211,10):
            for b in range(35,136,10):
                if not valid(a,b):
                    continue
                q = (a,b)
                for pulse in pulses:
                    x,y = hand.vendor_forward(*q)[1]
                    dx,dy = ((0,1),(0,-1),(1,0),(-1,0))[pulse-1]
                    q = hand.vendor_inverse(x+hand.HAND_STEP_M*dx, y+hand.HAND_STEP_M*dy, q)
                    if not q or not valid(*q) or q[0] > 218:
                        break
                else:
                    for j in range(3):
                        m3 = q[0]+10*(math.floor((235-q[0])/10)+j)
                        for k in range(8):
                            m4 = q[1]+10*(math.floor((60-q[1])/10)+k)
                            if not valid(m3,m4):
                                continue
                            key = round(m3,6),round(m4,6)
                            if key in seen:
                                continue
                            seen.add(key)
                            T = hand.hand_pose((m3,m4,0,90))
                            ref = T[:3,:3] @ hand.grasp_reference()+T[:3,3]
                            ref[1] += .036
                            if not .025 < ref[2] < .075:
                                continue
                            tip = T[:3,:3] @ vertices[(vertices @ T[2,:3]).argmin()] + T[:3,3]
                            result.append((tip[2],tip[0]-ref[0],(m3,m4),(a,b),pulses,q,ref))
    return result


def moves(start, goal):
    """Shortest valid signed joint sequence on the current 10-degree lattice."""
    from collections import deque
    target = tuple(round((b-a)/10) for a,b in zip(start,goal))
    if any(abs(a+10*t-b)>1e-6 for a,t,b in zip(start,target,goal)):
        return None
    queue = deque([((0,0),[])])
    seen = {(0,0)}
    while queue:
        (i,j),path = queue.popleft()
        if (i,j) == target:
            return path
        for u,v in ((1,1),(1,0),(1,-1),(0,1),(0,-1),(-1,0),(-1,-1),(-1,1)):
            key = i+u,j+v
            if key in seen:
                continue
            seen.add(key)
            a,b = start[0]+10*key[0],start[1]+10*key[1]
            if a <= max(start[0],goal[0]) and valid(a,b):
                queue.append((key,path+[(u,v,0)]))
    return None


def arm(world, signed):
    world.handle_rpc('app_arm_move', {'m':[2 if s<0 else s for s in signed]})
    return world.last_arm_result == 'applied'


def setup(world, path, pulses):
    for step in path:
        if not arm(world,step):
            return False
    for pulse in pulses:
        world.handle_rpc('app_arm_direction_move', {'direction':pulse})
        if world.last_arm_result != 'applied':
            return False
    return True


def plan(world, obj, *, budget=None, max_probes=None):
    """Test candidate pinch and transfer in a private world before moving the robot."""
    sim = copy.copy(world)
    sim.model = copy.copy(world.model)
    sim.data = copy.copy(world.data)
    sim.pickup = PickupGeometry(sim)
    sim.last_grasp = {}
    sim.joints = dict(world.joints)
    sim.pose = list(world.pose)
    _,sy,z = obj['size']
    x,y = world._get_object_pos('target')[:2]
    angle = obj['yaw']
    heading = math.remainder(angle-math.pi/2, math.pi)
    c,s = math.cos(heading),math.sin(heading)
    def rank(item):
        h,_,goal,_,pulses,_,ref = item
        return abs(h-2.034*z) + .003*abs(ref[0]-.4) + .00003*len(pulses)
    probes = 0
    for h,offset,goal,pre,pulses,q,ref in sorted(candidates(),key=rank):
        if not 1.995*z < h < 2.09*z:
            continue
        path = moves((world.joints['m3'],world.joints['m4']),pre)
        descent = moves(q,goal)
        if path is None or not descent:
            continue
        fractions = (.52,-.52,.45,-.45,.58,-.58,.39,-.39,.49,-.49)
        if budget is not None:
            remaining = budget-len(path)-len(pulses)-len(descent)-1
            if remaining <= 0:
                continue
            fractions = (.52,-.52,.45,-.45)
        for fraction in fractions:
            point = ref.copy()
            point[0] += offset+fraction*sy
            if not .32 < point[0] < .49:
                continue
            if budget is not None:
                target = np.array([x,y])
                travel = target-[c*point[0]-s*point[1],s*point[0]+c*point[1]]
                if np.linalg.norm(travel) > remaining*.0195:
                    continue
            probes += 1
            if max_probes is not None and probes > max_probes:
                return None
            sim.pose = [x-c*point[0]+s*point[1],y-s*point[0]-c*point[1],heading]
            sim.joints.update(m3=goal[0],m4=goal[1],m5=0,m6=44)
            sim._sync_kinematics()
            # Cheap late-closure filter. Always recheck the full opening below.
            if not sim.pickup.pinch(sim,'target'):
                continue
            sim.joints['m6'] = 90
            sim._sync_kinematics()
            sim.handle_rpc('app_grip',{'flag':0})
            if not sim.gripped_object:
                continue
            sim.gripped_object = None
            sim.pickup.reset()
            sim.data.qpos[:] = world.data.qpos
            sim.pose = list(world.pose)
            sim.joints = dict(world.joints)
            sim._sync_kinematics()
            if not setup(sim,path,pulses):
                continue
            base = route(angle,x,y,(goal,point,math.pi/2))
            if budget is not None and len(base) > remaining:
                radius = min(point[0]-.001, .35, .269+sy)
                base = compact(angle,x,y,point,remaining,radius)
                if not base:
                    continue
            elif len(base) > 40:
                # Start with a body-radius allowance plus the garment's long half-extent.
                # The actual CAD sweep below still decides acceptance.
                radius = min(point[0]-.001, .35, .269+sy)
                for count in (36, 37, 38, 40, 43):
                    short = compact(angle,x,y,point,count,radius)
                    if short:
                        base = short
                        break
            for seq,(vx,omega) in enumerate(base):
                if sim.handle_rpc('app_rc_move',[dict(velocity=vx,omega=omega,duration=250,seqnum=seq+1)])[0] != 'ok':
                    break
            else:
                if all(arm(sim,step) for step in descent):
                    sim.handle_rpc('app_grip',{'flag':0})
                    if sim.gripped_object:
                        return path,pulses,point,descent,base
    return None


def compact(angle,x,y,point,n,margin=.35):
    """Fit bounded controls with the simulator's midpoint odometry and asymmetric yaw.

    The radial constraint guides the optimizer. Only the replayed CAD sweep
    determines whether a proposed sequence is safe to execute.
    """
    from scipy.optimize import minimize
    yaw = math.remainder(angle-math.pi/2, math.pi)
    c,s = math.cos(yaw),math.sin(yaw)
    target = np.array([x,y])
    end = target - [c*point[0]-s*point[1],s*point[0]+c*point[1]]
    lower = np.tril(np.ones((n,n)))
    mid = lower-.5*np.eye(n)

    # Normalize each control to its maximum pulse. A 250 ms pulse at 0.12 m/s
    # covers 19.5 mm after the simulator gain. At 0.8 rad/s the two yaw
    # limits are +0.14 and -0.13 radians, depending on the direction.
    def sample(z):
        d = .0195*z[:n]
        t = .14*mid@z[n:]
        u = np.array([np.cos(t),np.sin(t)])
        pos = np.cumsum(u*d,axis=1).T
        # Analytic position derivatives with respect to speed and yaw.
        J = np.stack([
            np.hstack((lower * (.0195 * u[i]), .14 * lower @ ((du*d)[:, None] * mid)))
            for i, du in enumerate((-u[1], u[0]))
        ], axis=1)
        return pos,J

    def eq(z):
        pos,J=sample(z)
        return np.r_[pos[-1]-end,.14*sum(z[n:])-yaw],np.vstack((J[-1],np.r_[np.zeros(n),np.full(n,.14)]))

    def clear(z):
        pos,J=sample(z)
        return ((pos-target)**2).sum(1)-margin**2,2*np.einsum('ij,ijk->ik',pos-target,J)

    for sign in [1, -1]:
        peak = math.remainder(math.atan2(end[1],end[0])+(sign<0)*math.pi,math.tau)
        n1,n2=math.ceil(abs(peak)/.134),math.ceil(abs(peak-yaw)/.134)
        if n1 + n2 > n:
            continue
        z = np.r_[
            np.full(n, sign*.7),
            np.full(n1, peak/(.14*max(n1,1))),
            np.zeros(n-n1-n2),
            np.full(n2, (yaw-peak)/(.14*max(1,n2))),
        ]
        res = minimize(
            lambda z: (z@z, 2*z), z, jac=True,
            bounds=[(-1,1)]*n + [(-.13/.14,1)]*n,
            method='SLSQP',
            constraints=[
                dict(type='eq', fun=lambda z: eq(z)[0], jac=lambda z: eq(z)[1]),
                dict(type='ineq', fun=lambda z: clear(z)[0], jac=lambda z: clear(z)[1]),
            ],
            options=dict(ftol=1e-10, maxiter=40),
        )
        if res.success and np.linalg.norm(eq(res.x)[0])<1e-9:
            t = res.x[n:]*.14
            return list(zip((res.x[:n]*.12).tolist(),(t/np.where(t>0,.175,.1625)).tolist()))
    return []
