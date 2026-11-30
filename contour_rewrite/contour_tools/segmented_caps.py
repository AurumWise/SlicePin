# SPDX-License-Identifier: GPL-3.0-or-later
"""Curved caps whose difficult sections are adjusted and triangulated locally."""
from collections import defaultdict
from statistics import median

from mathutils import Vector

from . import caps, geometry as geo, progress
from .connectors import inside
from .volume_caps import check_cancel


def edge_key(a, b):
    return (min(a, b), max(a, b))


def edges(face):
    return zip(face, face[1:] + face[:1])


def charts(ring, orthographic=False):
    import numpy as np

    origin = sum(ring, Vector()) / len(ring)
    points = np.asarray([tuple(p - origin) for p in ring])
    _, singular, basis = np.linalg.svd(points, full_matrices=False)
    across, along, axis = basis
    if orthographic:
        normal = Vector(axis).normalized()
        horizontal = normal.cross(Vector(across)).normalized()
        yield origin, normal, horizontal, normal.cross(horizontal), 0.
    if singular[-1] <= singular[0] * 1e-5:
        return
    # The fixed rim may double back in a parallel projection. Try a small
    # set of central projections from both sides, with different tilts.
    for tilt, factor in ((-.25, -.65), (-.25, -.61), (.25, -.65), (-.25, .65), (.25, .65),
                         (-.5, -.65), (.5, .65), (0., -.85), (0., .85)):
        normal = Vector(axis + along * tilt).normalized()
        horizontal = normal.cross(Vector(across)).normalized()
        vertical = normal.cross(horizontal)
        perspective = factor / max(abs((p - origin).dot(normal)) for p in ring)
        yield origin, normal, horizontal, vertical, perspective


def near_shell(points, tree, epsilon):
    center = sum(points, Vector()) / 3
    radius = max((point - center).length for point in points)
    return tree.find_nearest(center)[3] <= radius + epsilon * 8


def face_weights(resolution):
    for a in range(resolution + 1):
        for b in range(resolution + 1 - a):
            c = resolution - a - b
            if max(a, b, c) == resolution or (min(a, b, c) == 0 and max(a, b, c) * 2 == resolution):
                continue
            if a == b == c:
                continue
            yield a / resolution, b / resolution, c / resolution


def fit_inside(positions, faces, count, chart, tree, epsilon, resolution=0):
    """Keep each vertex on its projection ray while seating the cap."""
    origin, normal, _, _, perspective = chart

    def direction(point):
        delta = point - origin
        height = delta.dot(normal)
        return normal + (delta - normal * height) * (perspective / (1 + perspective * height))

    dirs = [direction(point) for point in positions]
    result = list(positions)
    offsets = [0.] * len(positions)
    inner_edges = sorted({edge_key(a, b) for face in faces for a, b in edges(face) if max(a, b) >= count})
    probes = [((i,), (1.,)) for i in range(count, len(positions))]
    probes.extend((edge, (.5, .5)) for edge in inner_edges)
    probes.extend((face, (1 / 3,) * 3) for face in faces)
    if resolution:
        weights = tuple(face_weights(resolution))
        probes.extend((face, weight) for face in faces
                      if near_shell([positions[i] for i in face], tree, epsilon) for weight in weights)
    probes_at = [[] for _ in positions]
    for index, (indices, weights) in enumerate(probes):
        for i, weight in zip(indices, weights):
            if i >= count and weight:
                probes_at[i].append(index)
    maximum_shift = epsilon * 3e4

    active_probes = range(len(probes))
    for _ in range(16):
        corrections = defaultdict(list)
        outside_probes = set()
        for visited, index in enumerate(active_probes):
            if visited % 4096 == 0:
                check_cancel()
            indices, weights = probes[index]
            point = sum((result[i] * w for i, w in zip(indices, weights)), Vector())
            distance = tree.find_nearest(point)[3]
            if distance <= epsilon * 8 or inside(tree, point, epsilon):
                continue
            outside_probes.add(index)
            ray = direction(point).normalized()
            entries = []
            for sign in (1., -1.):
                hit, _, _, travel = tree.ray_cast(point, ray * sign)
                if travel is None or travel >= max(maximum_shift, distance * 10):
                    continue
                margin = max(epsilon * 18, min(travel * .2, epsilon * 233))
                for clearance in (margin, epsilon * 16):
                    target = hit + ray * (sign * clearance)
                    if inside(tree, target, epsilon):
                        entries.append((travel, target))
                        break
            if not entries:
                continue
            _, target = min(entries, key=lambda entry: entry[0])
            active = [(i, w * dirs[i].dot(ray)) for i, w in zip(indices, weights) if i >= count and w]
            total = sum(weight * weight for _, weight in active)
            if total > 1e-15:
                for i, weight in active:
                    corrections[i].append((target - point).dot(ray) * weight / total)
        if not outside_probes:
            return result
        if not corrections:
            break
        for i, changes in corrections.items():
            offsets[i] += sum(changes) / len(changes) * .9
            result[i] = positions[i] + dirs[i] * offsets[i]
            if 1 + perspective * (result[i] - origin).dot(normal) <= .05:
                return None
            outside_probes.update(probes_at[i])
        active_probes = sorted(outside_probes)
    return None


class LocalRepair:
    """Reduce sharp hinges and refine the affected triangles in place."""

    def __init__(self, positions, faces, count, chart, tree, epsilon, resolution=0):
        self.positions = positions
        self.faces = list(faces)
        self.count = count
        self.tree = tree
        self.epsilon = epsilon
        self.weights = tuple(face_weights(resolution)) if resolution else ()
        self.expanded = bool(resolution)
        self.altitude = caps.shape_tolerance(positions)[1] * .01
        self.origin, self.axis, _, _, self.perspective = chart
        self.directions = [self.ray(position).normalized() for position in positions]
        self.normals = [self.normal(face) for face in faces]
        self.orientation = 1. if sum(n.dot(self.axis) for n in self.normals if n is not None) >= 0 else -1.
        self.index_faces()

    def ray(self, position):
        return self.axis + (position - self.origin) * self.perspective

    def normal(self, face):
        a, b, c = (self.positions[i] for i in face)
        normal = (b - a).cross(c - a)
        if normal.length > self.epsilon * .001 * max((b - a).length, (c - a).length):
            return normal.normalized()
        return None

    def sliver_cost(self, face):
        a, b, c = (self.positions[i] for i in face)
        ab, ac, bc = b - a, c - a, c - b
        altitude = ab.cross(ac).length / max(ab.length, ac.length, bc.length, 1e-15)
        return max(0., 1 - altitude / (self.altitude * 2)) ** 2

    def oriented(self, normal, face):
        ray = self.ray(self.positions[face[0]])
        return normal is not None and normal.dot(ray) * self.orientation > 1e-6

    def index_faces(self):
        self.incident = [[] for _ in self.positions]
        self.owners = defaultdict(list)
        for index, face in enumerate(self.faces):
            for a, b in edges(face):
                self.incident[a].append(index)
                self.owners[edge_key(a, b)].append(index)
        self.hinges = [(edge, tuple(pair)) for edge, pair in self.owners.items() if self.is_hinge(pair)]
        self.hinges_at = [[] for _ in self.positions]
        for _, pair in self.hinges:
            a, b = pair
            for i in set(self.faces[a]) | set(self.faces[b]):
                self.hinges_at[i].append(pair)

    def is_hinge(self, pair):
        return len(pair) == 2 and not caps.fixed_rim_corner(self.faces[pair[0]], self.faces[pair[1]], self.count)

    def outside(self, point):
        return self.tree.find_nearest(point)[3] > self.epsilon * 8 and not inside(self.tree, point, self.epsilon)

    def fits(self, face_indices):
        seen = set()
        for j in face_indices:
            face = self.faces[j]
            for a, b in edges(face):
                key = edge_key(a, b)
                if key not in seen:
                    if self.outside((self.positions[a] + self.positions[b]) * .5):
                        return False
                    seen.add(key)
            if self.outside(sum((self.positions[i] for i in face), Vector()) / 3):
                return False
            if self.weights:
                points = [self.positions[i] for i in face]
                if near_shell(points, self.tree, self.epsilon):
                    for weights in self.weights:
                        if self.outside(sum((point * w for point, w in zip(points, weights)), Vector())):
                            return False
        return True

    def energy(self, pairs, updated):
        return sum(max(0., .05 - self.hinge_dot(a, b, updated)) ** 2 for a, b in pairs)

    def hinge_dot(self, a, b, updated):
        left = updated[a] if a in updated else self.normals[a]
        right = updated[b] if b in updated else self.normals[b]
        assert left is not None and right is not None
        return left.dot(right)

    def trial_normals(self, face_indices):
        updated = {j: self.normal(self.faces[j]) for j in face_indices}
        if all(self.oriented(normal, self.faces[j]) for j, normal in updated.items()):
            return updated
        return None

    def move(self, vertex):
        positions, faces = self.positions, self.faces
        start = positions[vertex]
        ray = self.directions[vertex]
        affected = self.incident[vertex]
        pairs = self.hinges_at[vertex]
        neighbors = sorted({i for j in affected for i in faces[j] if i != vertex})
        limit = max(median((positions[i] - start).length for i in neighbors), self.epsilon * 10)
        mean = sum((positions[i] for i in neighbors), Vector()) / len(neighbors)
        changes = [mean - start]
        pulls = [(mean - start).dot(ray)]
        gradient = Vector()
        for a, b in pairs:
            dot = self.normals[a].dot(self.normals[b])
            for j, other in ((a, b), (b, a)):
                face = faces[j]
                reference = self.normals[j]
                if vertex not in face:
                    projection = reference.dot(ray)
                    if abs(projection) > .015:
                        distance = (positions[face[0]] - start).dot(reference)
                        pulls.append(distance / projection)
                        changes.append(reference * distance)
                elif dot < .05:
                    index = face.index(vertex)
                    nxt = positions[face[(index + 1) % 3]] - start
                    prev = positions[face[(index - 1) % 3]] - start
                    gradient += (nxt - prev).cross(self.normals[other] - reference * dot) * (
                        (.05 - dot) / nxt.cross(prev).length)
        normal = self.tree.find_nearest(start)[1]
        tangent = gradient - normal * normal.dot(gradient)
        directions = [gradient, tangent, gradient + normal * gradient.length, gradient - normal * gradient.length]
        directions.extend(Vector(v) for v in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)))
        changes.extend(direction.normalized() * limit * .16 for direction in directions)
        pulls.extend(fraction * limit for fraction in (-.4, -.1, -.03, .03, .1, .4))
        changes.extend(ray * distance for distance in sorted({min(max(t, -limit), limit)
                                                               for t in pulls if abs(t) > self.epsilon * .005}))

        best_score = self.energy(pairs, {}) + sum(self.sliver_cost(faces[j]) for j in affected)
        best = None
        for delta in changes:
            for fraction in (1., .5, .2, .065):
                trial = start + delta * fraction
                positions[vertex] = trial
                updated = self.trial_normals(affected)
                if updated is None:
                    continue
                score = self.energy(pairs, updated) + sum(self.sliver_cost(faces[j]) for j in affected)
                if score < best_score - 1e-8 and not self.outside(trial) and self.fits(affected):
                    best_score = score
                    best = trial, updated
        if best is None:
            positions[vertex] = start
            return False
        positions[vertex], updated = best
        for j, normal in updated.items():
            self.normals[j] = normal
        return True

    def quadrilateral(self, edge, pair):
        first, second = pair
        a, b = edge
        if (a, b) not in edges(self.faces[first]):
            a, b = b, a
        c = next(i for i in self.faces[first] if i not in edge)
        d = next(i for i in self.faces[second] if i not in edge)
        joints = {hinge for i in (a, b, c, d) for hinge in self.hinges_at[i]
                  if first in hinge or second in hinge}
        return a, b, c, d, self.energy(joints, {}) + sum(self.sliver_cost(self.faces[j]) for j in pair)

    def trial_hinges(self, indices):
        owners = defaultdict(list)
        for j in indices:
            for a, b in edges(self.faces[j]):
                owners[edge_key(a, b)].append(j)
        pairs = []
        for edge, local in owners.items():
            all_owners = local + [j for j in self.owners.get(edge, ()) if j not in indices]
            if self.is_hinge(all_owners):
                pairs.append(tuple(sorted(all_owners)))
        return sorted(set(pairs))

    def flip(self, edge, pair):
        first, second = pair
        a, b, c, d, score = self.quadrilateral(edge, pair)
        if max(c, d) < self.count or edge_key(c, d) in self.owners:
            return False
        old = self.faces[first], self.faces[second]
        self.faces[first], self.faces[second] = (c, a, d), (d, b, c)
        updated = self.trial_normals(pair)
        cost = self.energy(self.trial_hinges(pair), updated) + sum(self.sliver_cost(self.faces[j]) for j in pair) if updated else score
        if cost < score - 1e-6 and self.fits(pair):
            for i, normal in updated.items():
                self.normals[i] = normal
            return True
        self.faces[first], self.faces[second] = old
        return False

    def subdivide(self, edge, pair):
        """Refine a folded quadrilateral around a new interior vertex."""
        first, second = pair
        a, b, c, d, score = self.quadrilateral(edge, pair)
        if max(c, d) >= self.count and not self.expanded:
            return False
        positions, faces = self.positions, self.faces
        old = faces[first], faces[second]
        middle = len(positions)
        boundary = (c, a, d, b)
        fan = [(v, w, middle) for v, w in edges(boundary)]
        indices = first, second, len(faces), len(faces) + 1
        faces[first], faces[second] = fan[:2]
        faces.extend(fan[2:])
        joints = self.trial_hinges(indices)
        chord = (positions[c] + positions[d]) * .5
        internal = (positions[a] + positions[b]) * .5
        direction = (self.normals[first] + self.normals[second]).normalized()
        length = (positions[c] - positions[d]).length
        positions.append(chord)
        best = None
        for blend in (0., .1, .25, .4, .55, .7, .85, .95):
            base = chord.lerp(internal, blend)
            directions = [direction]
            if self.expanded:
                directions.extend((self.tree.find_nearest(base)[1], self.ray(base).normalized(),
                                   (positions[c] - positions[d]).normalized(),
                                   (positions[a] - positions[b]).normalized()))
            steps = (0., -.04, .04, -.1, .1, -.2, .2, -.4, .4)
            if self.expanded:
                steps += (-.02, .02)
            shifts = (axis * (step * length) for axis in directions for step in steps)
            for shift in shifts:
                trial = base + shift
                positions[middle] = trial
                updated = self.trial_normals(indices)
                if updated is None:
                    continue
                cost = self.energy(joints, updated) + sum(self.sliver_cost(faces[j]) for j in indices)
                if cost < score - 1e-6 and not self.outside(trial) and self.fits(indices):
                    best = trial, updated
                    score = cost
        if best is None:
            positions.pop()
            del faces[-2:]
            faces[first], faces[second] = old
            return False
        positions[middle], updated = best
        self.directions.append(self.ray(positions[middle]).normalized())
        self.normals[first], self.normals[second] = updated[first], updated[second]
        self.normals.extend(updated[j] for j in indices[-2:])
        return True

    def finish(self):
        if any(normal is None for normal in self.normals):
            return None
        for iteration in range(45):
            check_cancel()
            folds = sorted((self.normals[a].dot(self.normals[b]), a, b) for _, (a, b) in self.hinges
                           if self.normals[a].dot(self.normals[b]) < -.5)
            slivers = {j for j, face in enumerate(self.faces) if self.sliver_cost(face) >= .25} if self.weights else set()
            if not folds and not slivers:
                return self.positions, self.faces, self.count
            bad_vertices = [i for _, a, b in folds for i in set(self.faces[a]) | set(self.faces[b])]
            bad_vertices.extend(i for j in sorted(slivers) for i in self.faces[j])
            affected = list(dict.fromkeys(i for i in bad_vertices if i >= self.count))
            changed = sum(self.move(i) for i in affected)
            severe = {(a, b) for _, a, b in folds}
            severe.update(pair for _, pair in self.hinges if slivers.intersection(pair))
            if iteration >= 12 and (iteration % 3 == 0 or not changed):
                near = set(affected)
                choices = sorted((pair not in severe, edge, pair) for edge, pair in self.hinges
                                 if near.intersection(edge))
                if any(self.flip(edge, pair) for _, edge, pair in choices):
                    self.index_faces()
                    changed += 1
            if iteration >= 24 and (iteration % 3 == 0 or not changed):
                if any(self.subdivide(edge, pair) for edge, pair in self.hinges if pair in severe):
                    self.index_faces()
                    changed += 1
            if not changed and iteration >= 30:
                break
        return None


def refine_near_shell(mesh, patch, chart, tree, epsilon):
    for resolution in (6, 5):
        fitted = fit_inside(*patch, chart, tree, epsilon, resolution=resolution)
        if fitted is None:
            continue
        repair = LocalRepair(fitted, patch[1], patch[2], chart, tree, epsilon, resolution=resolution)
        refined = repair.finish()
        if refined is None:
            continue
        try:
            caps.validate(mesh, caps.check_patch(refined))
        except geo.GeometryError:
            continue
        for first in range(0, len(repair.faces), 1024):
            check_cancel()
            if not repair.fits(range(first, min(first + 1024, len(repair.faces)))):
                break
        else:
            return refined
    return None


def try_patch(mesh, ring, *, orthographic=False):
    if len(ring) < 4:
        return None
    tree = None
    for index, chart in enumerate(charts(ring, orthographic)):
        check_cancel()
        start = index * (10 if orthographic else 11)
        progress.report(start, 'Подбор изгиба стыка')
        try:
            positions, faces, count = caps.make_patch(ring, chart=chart)
            if tree is None:
                tree = geo.mesh_bvh(mesh)
                epsilon = geo.extent(mesh) * 1e-7
            progress.report(start + 2, 'Подгонка изогнутого стыка')
            fitted = fit_inside(positions, faces, count, chart, tree, epsilon)
            if fitted is None:
                continue
            progress.report(start + 5, 'Устранение складок по участкам')
            repair = LocalRepair(fitted, faces, count, chart, tree, epsilon)
            patch = repair.finish()
            if patch is None:
                repair.expanded = True
                patch = repair.finish()
            if patch is None:
                continue
            progress.report(start + 7, 'Уточнение стыка у оболочки')
            refined = refine_near_shell(mesh, patch, chart, tree, epsilon)
            if refined is not None:
                progress.report(start + 10, 'Изогнутый стык проверен')
                return refined
        except geo.GeometryError:
            continue
    return None
