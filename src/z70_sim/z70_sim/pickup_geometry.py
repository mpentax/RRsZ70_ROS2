"""Conservative CAD sweeps and quasi-static pickup of a folded cloth.

Distances in metres. The rendered primitives share one compliant envelope. A light object
can slide a short distance on the table while the linked jaws close. We do not
model material stresses, friction or force feedback.
"""
import math
from functools import lru_cache
import numpy as np
import mujoco as mj
from z70_description import arm_model as hand

# Margins for sampling and narrow-phase verification, not extra grasp reach.
CLEARANCE = .0005
TOUCH = .00010
SLIDE_LIMIT = .012
MIN_TRAVEL = 5.0
STEP_DEG = .25


def rotation(data, index):
    return data.geom_xmat[index].reshape(3, 3)


def mesh_distance(point, triangles):
    """Shortest distance to the CAD triangle soup, including edges and vertices."""
    a, b, c = triangles.transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    normal /= np.maximum(1e-20, np.linalg.norm(normal, axis=1, keepdims=True))
    inside = np.ones(len(a), dtype=bool)
    best = math.inf
    for start, end in ((a,b), (b,c), (c,a)):
        edge = end-start
        delta = point-start
        inside &= (np.cross(edge, delta)*normal).sum(1) >= 0
        t = ((delta*edge).sum(1) / np.maximum(1e-20, (edge*edge).sum(1))).clip(0, 1)
        best = min(best, np.linalg.norm(delta-edge*t[:,None], axis=1).min())
    plane = np.abs(((point-a)*normal).sum(1))
    return float(min(best, plane[inside].min(initial=np.inf)))


@lru_cache(maxsize=4)
def jaw_sections(path, side):
    """Clip each STL triangle into axial slabs before MuJoCo convexification.

    Every slab includes all edge/plane intersections. No gap can open between
    sections. These are non-rendering distance probes, not duplicate contacts.
    """
    tri = np.fromfile(path, dtype='3f4,(3,3)f4,u2', offset=84)['f1'].astype(float)
    vertices = tri.reshape(-1, 3)
    ends = np.roll(tri,-1,axis=1).reshape(-1,3)
    edges = np.linspace(vertices[:,0].min(), vertices[:,0].max(), 18)
    cuts = []
    for x in edges:
        mask = (vertices[:,0] < x) & (ends[:,0] > x)
        a,b = vertices[mask], ends[mask]
        cuts.append(a + (b-a)*((x-a[:,0])/(b[:,0]-a[:,0]))[:,None])
    assets, geoms = [], []
    for index,(lo,hi) in enumerate(zip(edges, edges[1:])):
        inside = vertices[(vertices[:,0]>=lo) & (vertices[:,0]<=hi)]
        points = np.unique(np.vstack((inside, cuts[index], cuts[index+1])),axis=0)
        coords = ' '.join(f'{v:.10g}' for v in points.ravel())
        name = f'pinch_{side}_{index}'
        assets.append(f'<mesh name="{name}" vertex="{coords}" inertia="convex"/>')
        geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" rgba="0 0 0 0" '
                     'contype="0" conaffinity="0" mass="0" group="5"/>')
    return ''.join(assets), ''.join(geoms)


MAX_COMPRESSION = 12  # percent, visual approximation, not a measured modulus


def soft_shape(obj):
    return obj.get('shape') in ('cloth', 'dodecahedron') or obj.get('category') == 'dodecahedron'


def dodeca_assets(diameter):
    """Flat bottom face, nominal face-to-face height, y across the open pads.

    Compile discrete shapes so both the renderer and GJK see the same vertices.
    """
    from itertools import product
    phi = (1 + math.sqrt(5)) / 2
    vertices = list(product((-1.,1.), repeat=3))
    for a,b in product((-1.,1.), repeat=2):
        for i in range(3):
            vertices.append(np.roll([0., a/phi, b*phi], i))
    points = np.array(vertices) @ hand.rpy([math.atan(phi),0,0]).T
    points *= diameter / np.ptp(points[:,2])
    meshes = []
    for n in range(MAX_COMPRESSION+1):
        v = points * [1., 1.-n/100, 1.]
        coords = ' '.join(f'{x:.10g}' for x in v.ravel())
        meshes.append(f'<mesh name="foam_{n}" vertex="{coords}" inertia="convex"/>')
    return ''.join(meshes)


class PickupGeometry:
    def __init__(self, world):
        model = self.model = world.model
        self.data = mj.MjData(model)
        self.floor = model.geom('floor').id
        self.jaws = [model.geom(f'jaw_{s}_visual').id for s in ('left','right')]
        self.sections = {j: [model.geom(f'pinch_{side}_{i}').id for i in range(17)]
                         for side,j in zip(('left','right'),self.jaws)}
        self.arm = [model.geom(s+'_visual').id for s in ('hand','link2','link1')]
        self.base = [model.geom(s+'_visual').id for s in ('chassis','bumper','lid')]
        self.wrist = model.body('arm_wrist_link').id
        self.parts = {}
        self.addr = {}
        for o in world.objects_spec:
            body = model.body('obj_'+o['name']).id
            self.parts[o['name']] = list(np.flatnonzero(model.geom_bodyid == body))
            self.addr[o['name']] = world._joint_qpos_adr('joint_obj_'+o['name'])
        self.indices = [world._joint_qpos_adr(k+'_joint') for k in ('m3','m4','m5','jaw_left','jaw_right')]
        self.base_idx = [world._joint_qpos_adr(k) for k in ('base_x','base_y','base_yaw')]
        self.triangles = {}
        for j in self.jaws:
            m = model.mesh(model.geom_dataid[j])
            faces = model.mesh_face[m.faceadr[0]:m.faceadr[0]+m.facenum[0]]
            self.triangles[j] = model.mesh_vert[m.vertadr[0]+faces].astype(float)
        self.foam = {o['name'] for o in world.objects_spec
                     if soft_shape(o) and o.get('shape') != 'cloth'}
        self.rest = model.geom_size.copy(), model.geom_pos.copy()
        self.reset()

    def squeeze(self, name, strain):
        """Approximate transverse compression of folds in the garment frame."""
        for g in self.parts[name]:
            if name in self.foam:
                mesh = self.model.mesh(f'foam_{round(strain*100)}')
                self.model.geom_dataid[g] = mesh.id
                self.model.geom_quat[g] = self.model.mesh_quat[mesh.id]
                self.model.geom_pos[g] = self.model.mesh_pos[mesh.id]
                self.model.geom_sameframe[g] = 0
                continue
            size, pos = self.rest
            scale = 1. - strain
            self.model.geom_size[g,0] = size[g,0]*scale
            self.model.geom_pos[g,0] = pos[g,0]*scale
        self.strain = strain

    def reset(self):
        for name in self.parts:
            self.squeeze(name, 0.)
        self.minimum = math.inf
        self.samples = 0
        self.rejected = {}
        self.observer = None
        self.path = []
        self.trace = []
        self.relative = None

    def gap(self, a, b, witness=None):
        return mj.mj_geomDistance(self.model, self.data, a, b, .1, witness)

    def jaw_gap(self, j, part, witness=None):
        broad = self.gap(j, part, witness)
        if broad > .001:
            return broad
        sample = min(self.sections[j], key=lambda k: self.gap(k,part))
        return self.gap(sample,part,witness)

    def pose(self, angles):
        a,b,c,d = angles
        opening = math.radians(d)*hand.CONFIG['opening_ratio']
        self.data.qpos[self.indices] = (math.radians(a-270), math.radians(180-b),
                                        -math.radians(c), opening, opening)
        mj.mj_fwdPosition(self.model, self.data)

    def clearance(self, held=None):
        moving = self.jaws+self.arm
        gap = min(self.gap(i, self.floor) for i in moving)
        if gap < CLEARANCE:
            return 'floor', gap
        for name, parts in self.parts.items():
            if name == held:
                continue
            for i in moving+self.base:
                for j in parts:
                    if (self.jaw_gap(i,j) if i in self.sections else self.gap(i,j)) < CLEARANCE:
                        return 'occupied', gap
        return '', gap

    def record(self, stage, margin):
        self.minimum = min(self.minimum, margin)
        self.samples += 1
        if self.observer is not None:
            self.observer(stage, self.data)

    def reject(self, reason):
        self.rejected[reason] = self.rejected.get(reason, 0)+1
        return reason

    def sweep(self, world, target=None, base=None):
        """Validate every interpolated step before committing any state."""
        d = self.data
        d.qpos[:] = world.data.qpos
        start = np.array([world.joints[k] for k in ('m3','m4','m5','m6')])
        if target is not None:
            end = np.array([target[k] for k in ('m3','m4','m5','m6')])
            count = max(1, math.ceil(abs(end-start).sum()/STEP_DEG))
        else:
            delta = np.subtract(base, world.pose)
            delta[2] = math.remainder(delta[2], math.tau)
            count = max(1, math.ceil((np.linalg.norm(delta[:2])+.6*abs(delta[2]))/.0008))
        if world.gripped_object and self.relative is not None:
            return self.reject('transfer_locked')
        smallest = math.inf
        accepted = []
        for i in range(1, count+1):
            if target is None:
                d.qpos[self.base_idx] = np.asarray(world.pose)+delta*(i/count)
                mj.mj_fwdPosition(self.model,d)
            else:
                self.pose(start+(end-start)*(i/count))
            reason, margin = self.clearance()
            if any(self.gap(i,j) < CLEARANCE for i in self.jaws+[self.arm[0]] for j in self.base):
                reason = 'chassis'
            if reason:
                return self.reject(reason)
            if self.observer:
                accepted.append(d.qpos.copy())
            smallest = min(smallest, margin)
        for qpos in accepted:
            d.qpos[:] = qpos
            mj.mj_fwdPosition(self.model,d)
            self.observer('drive' if target is None else 'arm',d)
        self.samples += count
        self.minimum = min(self.minimum, smallest)
        return ''

    def bilateral(self, parts):
        contacts = []
        for j in self.jaws:
            witness = np.zeros(6)
            g = min(parts, key=lambda k: self.jaw_gap(j,k))
            dist = self.jaw_gap(j,g,witness)
            contacts.append((dist, witness, g))
        return contacts

    def verify(self, contacts, axis, *, is_foam=False):
        """Reject convex-hull-only hits and top contacts masquerading as a pinch."""
        normals = []
        min_align = .35 if is_foam else .65
        max_dot = 0.0 if is_foam else -.5
        mesh_tol = .002 if is_foam else TOUCH
        for sign, j, (gap, pair, _) in zip((1,-1), self.jaws, contacts):
            if not 0 < gap <= TOUCH:
                return 'unilateral'
            local = (pair[:3]-self.data.geom_xpos[j]) @ rotation(self.data,j)
            if mesh_distance(local,self.triangles[j]) > mesh_tol:
                return 'hull_only'
            n = pair[:3]-pair[3:]
            n /= max(1e-12, np.linalg.norm(n))
            if sign*n.dot(axis) < min_align:
                return 'wrong_face'
            normals.append(n)
        dot = float(normals[0][:2].dot(normals[1][:2])) if is_foam else float(normals[0].dot(normals[1]))
        if dot > (-.15 if is_foam else -.5):
            return 'not_opposed'
        return ''

    def pinch(self, world, name):
        """Probe a linked, symmetric closure. Never change live state during a probe."""
        try:
            return self._probe(world, name)
        finally:
            self.squeeze(name, 0.)

    def _probe(self, world, name):
        self.path = []
        self.strains = []
        d = self.data
        d.qpos[:] = world.data.qpos
        start = [world.joints[k] for k in ('m3','m4','m5','m6')]
        opening = start[-1]
        addr = self.addr[name]
        origin = d.qpos[addr:addr+2].copy()
        parts = self.parts[name]
        self.pose(start)
        axis = d.xmat[self.wrist].reshape(3,3)[:,1].copy()
        axis[2] = 0
        axis /= max(1e-12,np.linalg.norm(axis))
        lateral = axis[:2]
        result = world.last_grasp[name] = dict(contact=False)
        def fail(reason):
            result['reason'] = reason
            self.path.clear()
            return False
        if opening < MIN_TRAVEL:
            return fail('closed')
        reason, margin = self.clearance()
        if reason:
            return fail('initial_overlap' if reason=='occupied' else reason)
        offset = 0.
        previous = opening
        min_floor = margin
        # Follow the feasible interval for a planar slide along the closing axis.
        # A jaw may push, never pull. Only accept a nonpenetrating final state.
        while previous > 0:
            angle = max(0., previous-STEP_DEG)
            self.pose((*start[:3], angle))
            for _ in range(16):
                contacts = self.bilateral(parts)
                gaps = [v[0] for v in contacts]
                if min(gaps) > 0:
                    break
                if previous-angle < 1.e-6:
                    return fail('jam')
                if sum(gaps) < 0 or max(gaps) < TOUCH:
                    angle = (previous+angle)/2
                    self.pose((*start[:3],angle))
                    continue
                sign = -1 if gaps[0] < gaps[1] else 1
                offset += sign*(TOUCH*.2-min(gaps))
                if abs(offset) > SLIDE_LIMIT:
                    return fail('slide_limit')
                d.qpos[addr:addr+2] = origin+offset*lateral
                mj.mj_fwdPosition(self.model,d)
            else:
                return fail('jam')
            reason, margin = self.clearance(name)
            if reason:
                return fail(reason)
            if any(self.gap(i,g) < CLEARANCE for i in self.arm for g in parts):
                return fail('housing')
            min_floor = min(min_floor, margin)
            self.path.append(d.qpos.copy())
            self.strains.append(self.strain)
            if max(gaps) <= TOUCH:
                if opening-angle < MIN_TRAVEL:
                    return fail('insufficient_travel')
                reason = self.verify(contacts, axis, is_foam=name in self.foam)
                if reason:
                    return fail(reason)
                # Only compress between verified opposing pads. Re-establish
                # bilateral contact at each increment before accepting a lift.
                if round(self.strain*100) < MAX_COMPRESSION:
                    self.squeeze(name, self.strain+.01)
                    previous = angle
                    continue
                result.update(contact=True, compression=self.strain, opening_deg=float(angle), gap_m=float(max(gaps)),
                              slide_m=float(offset), floor_m=float(min_floor),
                              surfaces=[self.model.geom(j).name for _,_,j in contacts])
                return True
            previous = angle
        return fail('unilateral')

    def carried_pose(self, name, qpos, wrist):
        addr = self.addr[name]
        pose = wrist @ self.relative
        qpos[addr:addr+3] = pose[:3,3]
        mj.mju_mat2Quat(qpos[addr+3:addr+7], pose[:3,:3].ravel())

    def transfer(self, world, name):
        self.squeeze(name, self.strains[-1])
        try:
            return self._transfer(world, name)
        finally:
            if world.gripped_object != name:
                self.squeeze(name, 0.)

    def _transfer(self, world, name):
        """Plan the entire carry before attaching. Preserve both wrist contacts."""
        d = self.data
        d.qpos[:] = self.path[-1]
        mj.mj_fwdPosition(self.model,d)
        obj = np.eye(4)
        addr = self.addr[name]
        obj[:3,3] = d.qpos[addr:addr+3]
        mj.mju_quat2Mat(obj_rot := np.empty(9),d.qpos[addr+3:addr+7])
        obj[:3,:3] = obj_rot.reshape(3,3)
        self.relative = np.linalg.inv(world._world_hand_pose()) @ obj
        result = world.last_grasp[name]
        start = np.array([world.joints[k] for k in ('m3','m4','m5')])
        end = np.array([hand.POSES['TRANSFER_POS'][k] for k in ('m3','m4','m5')])
        carry = []
        margin = result['floor_m']
        if world.grab_mode == 2:
            # Raise first, tucking M4 <= 105 deg so the lift stays inside the 0.367 m reach guard.
            mid = np.array([max(180.,start[0]-40), min(start[1], 105.), start[2]])
            for a,b in ((start,mid),(mid,end)):
                for q in np.linspace(a,b,math.ceil(abs(b-a).sum()/STEP_DEG)+1)[1:]:
                    self.pose((*q,result['opening_deg']))
                    wrist = np.eye(4)
                    wrist[:3,:3] = d.xmat[self.wrist].reshape(3,3)
                    wrist[:3,3] = d.xpos[self.wrist]
                    self.carried_pose(name,d.qpos,wrist)
                    mj.mj_fwdPosition(self.model,d)
                    reason, gap = self.clearance(name)
                    margin = min(margin,gap)
                    if hand.vendor_check(*q) != 'SUCCESS' or hand.vendor_forward(*q[:2])[1][0] > .367:
                        reason = 'lift_limits'
                    if any(self.gap(i,j)<CLEARANCE for i in self.jaws+[self.arm[0]] for j in self.base):
                        reason = 'lift_chassis'
                    for g in self.parts[name]:
                        if self.gap(g,self.floor) < -1e-6:
                            reason = 'carry_floor'
                        if any(self.gap(g,i) < 0 for i in self.arm+self.base):
                            reason = 'carry_collision'
                    if reason:
                        self.relative = None
                        result.update(contact=False,reason=reason)
                        self.path.clear()
                        return False
                    carry.append(d.qpos.copy())
        for stage, path in [('close',self.path),('lift',carry)]:
            for index, pose in enumerate(path):
                if stage == 'close':
                    self.squeeze(name, self.strains[index])
                d.qpos[:] = pose
                if self.observer:
                    mj.mj_fwdPosition(self.model,d)
                self.record(stage,margin)
        world.data.qpos[:] = d.qpos
        world.joints['m6'] = result['opening_deg']
        if carry:
            for k,value in zip(('m3','m4','m5'),end):
                world.joints[k] = float(value)
        world.gripped_local_offset = self.relative[:3,3].copy()
        world.gripped_object = name
        world.gripped_rel_yaw = math.atan2(obj[1,0],obj[0,0])-world.pose[2]
        result['lift_samples'] = len(carry)
        return True
