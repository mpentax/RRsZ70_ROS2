"""Build display clearances from unmodified binary CAD exports using NumPy."""
from pathlib import Path
import struct

import numpy as np


CAD = Path(__file__).resolve().parent / 'cad'
PARTS = ('link1', 'hand', 'jaw_left', 'jaw_right')
FACET = np.dtype([('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attr', '<u2')])


def components(points):
    """Group by shared edges. Facet counts identify the shells in these exports."""
    parent = list(range(len(points)))
    edges = {}

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    _, ids = np.unique(points.reshape(-1, 3), axis=0, return_inverse=True)
    for i, (a, b, c) in enumerate(ids.reshape(-1, 3)):
        for edge in ((a, b), (b, c), (c, a)):
            other = edges.setdefault(tuple(sorted(edge)), i)
            parent[root(i)] = root(other)
    groups = {}
    for i in range(len(points)):
        groups.setdefault(root(i), []).append(i)
    return list(groups.values())


def fit(part, source):
    rows = np.frombuffer(source, dtype=FACET, offset=84).copy()
    if len(rows) != struct.unpack_from('<I', source, 80)[0]:
        raise ValueError('Invalid binary STL')
    groups = components(rows['points'])
    sizes = {'link1': (672,), 'hand': (548, 952), 'jaw_left': (356,), 'jaw_right': (356,)}
    for size in sizes[part]:
        indices, = (group for group in groups if len(group) == size)
        original = rows['points'][indices].astype(float)
        p = original * 1000  # All offsets below are millimetres.
        x, y, z = np.moveaxis(p, 2, 0)
        if part == 'link1':
            # Taper the cover ends clear of both hubs. Recess the sloped
            # inner face where the folded shoulder passes under the cover.
            z -= 1.7 * np.clip((z - (.091 * x - 9.3)) / 2.8, 0., 1.)
            x += np.interp(x, [17., 30., 145., 160.], [1.2, 0., 0., -1.8])
        elif part == 'hand':
            # The wrist turns around X. Keep the lower rear shell beyond
            # the 111.210 mm forearm end for every M5 angle (pivot 115.7).
            if size == 952:
                x += 1.50 * np.clip((3. - x) / 8.79, 0., 1.)
            # Relieve the two slot lips, tapering to zero toward the lens.
            w = np.clip((x - 41.) / 6., 0., 1.) * np.clip((abs(y) - 2.) / 3., 0., 1.)
            if size == 548:
                z += w * .58 * np.maximum(0., 4.4 - z)
            else:
                z += w * .48 * np.minimum(0., -2.7 - z)
        else:
            # The two closed pad skins overlap by about 0.031 mm.
            y += .018 if part == 'jaw_left' else -.018
        adjusted = (p / 1000).astype('<f4')
        changed = np.any(adjusted != original, axis=(1, 2))
        idx = np.asarray(indices)[changed]
        rows['points'][idx] = adjusted[changed]

        def normals(v):
            n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
            return n / np.linalg.norm(n, axis=1)[:, None]

        normal = normals(adjusted[changed].astype(float))
        if not np.all(np.sum(normal * normals(original[changed]), axis=1) > 0):
            raise ValueError(f'{part}: inverted or degenerate facet')
        rows['normal'][idx] = normal
    return source[:84] + rows.tobytes()


if __name__ == '__main__':
    for name in PARTS:
        data = fit(name, (CAD / f'cad_{name}.stl').read_bytes())
        (CAD / f'cad_{name}_clearance.stl').write_bytes(data)
