# SPDX-License-Identifier: GPL-3.0-or-later
"""Build a difficult contact surface in two charts with a common internal rim."""
from mathutils import Vector

from . import caps, geometry as geo, progress
from .connectors import inside
from .segmented_caps import edges, try_patch as bent_patch
from .volume_caps import check_cancel


def split_rim(ring, a, b):
    count = len(ring)
    diagonal = [ring[a].lerp(ring[b], i / 12) for i in range(1, 12)]
    added = list(range(count, count + len(diagonal)))
    borders = (list(range(a, b + 1)) + added[::-1], list(range(b, count)) + list(range(a + 1)) + added)
    return ring + diagonal, borders


def projection_rank(points):
    """Rank a candidate by boundary crossings and deviation from its fitted plane."""
    import numpy as np

    xyz = np.asarray([tuple(point) for point in points], dtype=np.float64)
    if len(xyz) > 2048:
        xyz = xyz[np.linspace(0, len(xyz), 2048, endpoint=False, dtype=np.intp)]
    xyz -= xyz.mean(axis=0)
    _, singular, basis = np.linalg.svd(xyz, full_matrices=False)
    a = xyz @ basis[:2].T
    b = np.roll(a, -1, axis=0)
    low, high = np.minimum(a, b), np.maximum(a, b)
    order = np.argsort(low[:, 0])
    first = np.arange(len(a)) + 1
    last = np.searchsorted(low[order, 0], high[order, 0], side='right')
    lengths = last - first
    left = np.repeat(order, lengths)
    right = order[np.arange(lengths.sum()) + np.repeat(first - np.cumsum(lengths) + lengths, lengths)]
    distance = abs(left - right)
    possible = ((low[left, 1] <= high[right, 1]) & (low[right, 1] <= high[left, 1]) &
                (distance != 1) & (distance != len(a) - 1))
    left, right = left[possible], right[possible]

    def cross(x, y):
        return x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]

    u, v, offset = b[left] - a[left], b[right] - a[right], a[right] - a[left]
    det = cross(u, v)
    s, t = cross(offset, v), cross(offset, u)
    crossings = ((abs(det) > 1e-17) & (s * det > 0) & (t * det > 0) & (abs(s) < abs(det)) & (abs(t) < abs(det)))
    return int(crossings.sum()), float(singular[-1] / max(singular[0], 1e-15))


def interior_diagonals(ring, tree, epsilon):
    import numpy as np

    lengths = np.cumsum([0.] + [(b - a).length for a, b in zip(ring, ring[1:] + ring[:1])])
    perimeter = lengths[-1]
    indices = sorted({min(len(ring) - 1, int(i)) for i in np.searchsorted(
        lengths, np.linspace(0., perimeter, 32, endpoint=False))})
    choices = []
    for index, a in enumerate(indices):
        check_cancel()
        start = ring[a]
        for b in indices[index + 1:]:
            ratio = (lengths[b] - lengths[a]) / perimeter
            end = ring[b]
            if not .2 <= ratio <= .8 or (end - start).length < perimeter * .03:
                continue
            if any(not inside(tree, start.lerp(end, i / 40), epsilon) for i in range(1, 40)):
                continue
            points, borders = split_rim(ring, a, b)
            ranks = [projection_rank([points[i] for i in border]) for border in borders]
            choices.append((sum(rank[0] for rank in ranks), max(rank[1] for rank in ranks), abs(.5 - ratio), a, b))
    return sorted(choices)


def make_region(mesh, ring):
    try:
        patch = caps.make_patch(ring)
        caps.validate(mesh, patch)
        return patch
    except geo.GeometryError:
        return bent_patch(mesh, ring, orthographic=True)


def merge_regions(points, borders, patches, count):
    combined = []
    for border, (positions, faces, boundary_count) in zip(borders, patches):
        assert boundary_count == len(border)
        start = len(points)
        points.extend(positions[boundary_count:])
        mapping = border + list(range(start, len(points)))
        reverse = not any((0, 1) in edges(face) for face in faces)
        combined.extend(tuple(mapping[i] for i in (face[::-1] if reverse else face)) for face in faces)
    return points, combined, count


def try_patch(mesh, ring):
    if len(ring) < 8:
        return None
    progress.report(0, 'Поиск линии между участками стыка')
    tree = geo.mesh_bvh(mesh)
    choices = interior_diagonals(ring, tree, geo.extent(mesh) * 1e-7)
    for index, (_, _, _, a, b) in enumerate(choices[:6]):
        check_cancel()
        points, borders = split_rim(ring, a, b)
        patches = []
        start = 12 + 14 * index
        for section, border in enumerate(borders):
            progress.report(start + 6 * section, f'Построение участка {section + 1}/2')
            with progress.span(start + 6 * section, start + 6 * section + 6):
                patch = make_region(mesh, [points[i] for i in border])
            if patch is None:
                break
            patches.append(patch)
        if len(patches) != 2:
            continue
        progress.report(start + 12, 'Проверка объединённого стыка')
        try:
            result = merge_regions(points, borders, patches, len(ring))
            caps.validate(mesh, caps.check_patch(result))
            return result
        except geo.GeometryError:
            continue
    return None
