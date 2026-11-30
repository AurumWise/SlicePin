# SPDX-License-Identifier: GPL-3.0-or-later
"""Geometry algorithms authored for this project; no UI or operator state.

All inputs and outputs are in world space. Mesh datablocks returned here are
owned by the caller. Surface cuts disconnect adjacency at closed edge routes;
pockets use the routed skin patch to form a separate insert and recess.
"""
from heapq import heappop, heappush
from math import isfinite

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree
from mathutils.geometry import tessellate_polygon, intersect_line_line


class GeometryError(ValueError):
    def __init__(self,message,*,segments=(),polygons=(),patch=None,reason=''):
        super().__init__(message)
        # Copy positions now: the temporary BMesh is freed before UI feedback.
        self.segments=[tuple(Vector(p) for p in edge) for edge in segments]
        self.polygons=[tuple(Vector(p) for p in face) for face in polygons]
        self.patch=patch
        self.reason=reason


def connected_outline_error(bm,routes,barriers):
    """Show a real surviving face path across a closed rim, never invent a cut."""
    from collections import deque
    edge=next((bm.edges.get((bm.verts[a],bm.verts[b]))
               for route in routes for a,b in zip(route,route[1:]+route[:1])
               if len(bm.edges.get((bm.verts[a],bm.verts[b])).link_faces)==2),None)
    path=[]
    if edge is not None:
        start,goal=edge.link_faces
        queue=deque([start]);previous={start:None}
        while queue:
            face=queue.popleft()
            if face==goal:break
            for adjacent in face.edges:
                if adjacent.index in barriers:continue
                for other in adjacent.link_faces:
                    if other not in previous:
                        previous[other]=face;queue.append(other)
        if goal in previous:
            face=goal
            while face is not None:
                path.append(face);face=previous[face]
    centers=[face.calc_center_median() for face in path]
    return GeometryError('Контур замкнут, но стороны соединены в другом месте. Красным показан путь соединения.',
                         reason='CONNECTED',polygons=[[v.co for v in face.verts] for face in path],
                         segments=list(zip(centers,centers[1:])))


def extent(mesh):
    if not mesh.vertices:
        raise GeometryError("У объекта нет вершин")
    import numpy as np
    coords=np.empty(len(mesh.vertices)*3,dtype=np.float32)
    mesh.vertices.foreach_get('co',coords);coords=coords.reshape((-1,3))
    lo=Vector(coords.min(axis=0));hi=Vector(coords.max(axis=0))
    return max((hi-lo).length, 1e-8)


def mesh_bvh(mesh):
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.normal_update()
        return BVHTree.FromBMesh(bm, epsilon=0.0)
    finally:
        bm.free()


def snapshot(obj, depsgraph):
    from .projections import world_matrix
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph),
                                         preserve_all_data_layers=True, depsgraph=depsgraph)
    matrix=world_matrix(obj)
    mesh.transform(matrix)
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        if matrix.determinant() < 0:
            bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
        bm.normal_update()
        bm.to_mesh(mesh)
    finally:
        bm.free()
    mesh.update()
    return mesh


def clean_loop(points, tolerance):
    result = []
    for value in points:
        p = Vector(value)
        if not all(isfinite(x) for x in p):
            raise GeometryError("В контуре есть неверные координаты")
        if not result or (p-result[-1]).length > tolerance:
            result.append(p)
    if len(result) > 1 and (result[-1]-result[0]).length <= tolerance:
        result.pop()
    if len(result) < 3:
        raise GeometryError("Замкнутая обводка требует минимум трёх разных точек")
    return result


def sample_closed(points, spacing, limit=4096):
    result = []
    for i, a in enumerate(points):
        b = points[(i+1) % len(points)]
        count = max(1, int((b-a).length / spacing) + 1)
        if len(result)+count > limit:
            raise GeometryError("Слишком длинный контур: увеличьте ширину или упростите линию")
        result.extend(a.lerp(b, k/count) for k in range(count))
    return result


def validate_simple_loop(points,tolerance):
    """Reject crossing or overlapping non-neighbouring segments in 3D."""
    segments=list(zip(points,points[1:]+points[:1]))
    for i,(a,b) in enumerate(segments):
        for j in range(i+2,len(segments)):
            if i==0 and j==len(segments)-1:continue
            c,d=segments[j]
            if any(max(a[k],b[k])+tolerance<min(c[k],d[k]) or
                   max(c[k],d[k])+tolerance<min(a[k],b[k]) for k in range(3)):continue
            near=intersect_line_line(a,b,c,d)
            crosses=(near is not None and (near[0]-near[1]).length<=tolerance and
                     segment_distance(near[0],a,b)<=tolerance and segment_distance(near[1],c,d)<=tolerance)
            overlaps=any(segment_distance(p,c,d)<=tolerance for p in (a,b)) or any(segment_distance(p,a,b)<=tolerance for p in (c,d))
            if crosses or overlaps:
                raise GeometryError('Контур пересекает сам себя; поправьте обводку',segments=[(a,b),(c,d)])


def segment_distance(point, a, b):
    delta = b-a
    t = min(1., max(0., (point-a).dot(delta) / max(delta.length_squared, 1e-30)))
    return (point-(a+delta*t)).length


def face_groups(bm, barriers):
    unseen = set(bm.faces)
    groups = []
    while unseen:
        start = unseen.pop()
        group, stack = {start.index}, [start]
        while stack:
            face = stack.pop()
            for edge in face.edges:
                if edge.index in barriers:
                    continue
                for other in edge.link_faces:
                    if other in unseen:
                        unseen.remove(other)
                        group.add(other.index)
                        stack.append(other)
        groups.append(group)
    return groups


def cap_cycle(bm, ring):
    """Use fresh interior vertices so cap chords cannot reuse source edges.

    On a scanned mesh a tessellation diagonal can already be an interior edge
    of the skin. Reusing it would attach four faces to one edge. Splitting cap
    diagonals at fresh midpoints avoids that topological collision entirely.
    """
    lookup = {tuple(v.co): v for v in ring}
    if len(lookup) != len(ring):
        raise GeometryError("На границе есть совпадающие вершины")
    boundary = {frozenset((a, b)) for a, b in zip(ring, ring[1:]+ring[:1])}
    first_edge = next(e for e in ring[0].link_edges if e.other_vert(ring[0]) == ring[1] and e.link_faces)
    skin_direction = next(loop.vert == ring[0] for loop in first_edge.link_faces[0].loops if loop.edge == first_edge)
    caps = []
    # A contact that is star-shaped in its own frame gets a compact fan.
    # Scanned boundaries have many almost-collinear vertices; a long-ear
    # tessellation produces needle triangles that Boolean solvers reject.
    center=sum((v.co for v in ring),Vector())/len(ring)
    normal=sum((a.co.cross(b.co) for a,b in zip(ring,ring[1:]+ring[:1])),Vector())
    if normal.length>1e-10:
        normal.normalize()
        turns=[(b.co-a.co).cross(center-a.co).dot(normal) for a,b in zip(ring,ring[1:]+ring[:1])]
        if min(turns)>-1e-8:
            middle=bm.verts.new(center)
            caps=[bm.faces.new((a,b,middle)) for a,b in zip(ring,ring[1:]+ring[:1])]
            cap_face=next(face for face in first_edge.link_faces if face in caps)
            cap_direction=next(loop.vert==ring[0] for loop in cap_face.loops if loop.edge==first_edge)
            if cap_direction==skin_direction:bmesh.ops.reverse_faces(bm,faces=caps)
            return
    midpoints = {}
    triangles = tessellate_polygon([[v.co.copy() for v in ring]])
    if not triangles:
        raise GeometryError("Не удалось построить крышку контура")
    incidence = {}
    for triangle in triangles:
        indices = [p if isinstance(p, int) else ring.index(lookup[tuple(p)]) for p in triangle]
        for a, b in zip(indices, indices[1:]+indices[:1]):
            key = tuple(sorted((a, b)))
            incidence[key] = incidence.get(key, 0)+1
    invalid = [key for key, count in incidence.items()
               if count != (1 if (key[1]-key[0] in {1, len(ring)-1}) else 2)]
    if invalid:
        raise GeometryError("Проекция крышки неоднозначна; уточните обводку")
    for triangle in triangles:
        vertices = [ring[p] if isinstance(p, int) else lookup[tuple(p)] for p in triangle]
        center = bm.verts.new(sum((v.co for v in vertices), Vector())/3)
        for a, b in zip(vertices, vertices[1:]+vertices[:1]):
            key = frozenset((a, b))
            if key in boundary:
                caps.append(bm.faces.new((a, b, center)))
            else:
                if key not in midpoints:
                    midpoints[key] = bm.verts.new((a.co+b.co)*.5)
                mid = midpoints[key]
                caps.append(bm.faces.new((a, mid, center)))
                caps.append(bm.faces.new((mid, b, center)))
    cap_face = next(face for face in first_edge.link_faces if face in set(caps))
    cap_direction = next(loop.vert == ring[0] for loop in cap_face.loops if loop.edge == first_edge)
    if cap_direction == skin_direction:
        bmesh.ops.reverse_faces(bm, faces=caps)
    interior=list({v for face in caps for v in face.verts}-set(ring))
    for _ in range(20):
        bmesh.ops.smooth_vert(bm,verts=interior,factor=.5,use_axis_x=True,use_axis_y=True,use_axis_z=True)


def route_closed(bm, samples, tree, scale):
    anchors = []
    for sample_index,p in enumerate(samples):
        _, idx, distance = tree.find(p)
        if anchors:
            ties=tree.find_range(p,distance+scale*1e-6)
            idx=min(ties,key=lambda hit:(hit[0]-bm.verts[anchors[-1]].co).length_squared)[1]
        if not anchors or idx != anchors[-1]:
            if idx in anchors:
                previous=anchors.index(idx)
                if previous<4 and sample_index>len(samples)*.9:
                    anchors=anchors[previous:]
                    break
                if len(anchors)-previous>4:
                    raise GeometryError('Граница пересекает сама себя; поправьте обводку',
                                        segments=[(bm.verts[anchors[-1]].co,p)])
                del anchors[previous+1:]
                continue
            anchors.append(idx)
    if len(anchors) > 1 and anchors[0] == anchors[-1]:
        anchors.pop()
    # Dense samples on irregular triangulation can reserve every neighbour of
    # a vertex in the wrong order. Leave room for the edge path between guides.
    spaced=[]
    for idx in anchors:
        edges=sorted(e.calc_length() for e in bm.verts[idx].link_edges)
        spacing=max(scale/120,(edges[len(edges)//2]*2 if edges else 0))
        if not spaced or (bm.verts[idx].co-bm.verts[spaced[-1]].co).length>=spacing:spaced.append(idx)
    if len(spaced)>=3:anchors=spaced
    if len(set(anchors)) < 3:
        raise GeometryError("Сетка слишком редкая для этой обводки; подразделите поверхность")
    route, barriers = [], set()
    occupied, reserved = set(), set(anchors)
    for index, start in enumerate(anchors):
        goal = anchors[(index+1) % len(anchors)]
        a, b = bm.verts[start].co, bm.verts[goal].co
        corridor = max((b-a).length*1.5, scale*.002)
        costs, previous, queue = {start: 0.}, {}, [(0., start)]
        while queue:
            _, current = heappop(queue)
            if current == goal:
                break
            vertex = bm.verts[current]
            for edge in vertex.link_edges:
                nxt = edge.other_vert(vertex)
                if nxt.index not in {start, goal} and (nxt.index in occupied or nxt.index in reserved):
                    continue
                off = segment_distance(nxt.co, a, b)
                if off > corridor:
                    continue
                cost = costs[current] + edge.calc_length() * (1+8*(off/corridor)**2)
                if cost < costs.get(nxt.index, float('inf')):
                    costs[nxt.index] = cost
                    previous[nxt.index] = (current, edge.index)
                    heappush(queue, (cost+(nxt.co-b).length, nxt.index))
        if goal not in previous:
            raise GeometryError("Не удалось проложить локальную границу на сетке",segments=[(a,b)])
        chain = [goal]
        cur = goal
        while cur != start:
            cur, edge_idx = previous[cur]
            barriers.add(edge_idx)
            chain.append(cur)
        segment = list(reversed(chain[1:]))
        route.extend(segment)
        occupied.update(segment)
    if len(route) != len(set(route)):
        raise GeometryError("Граница пересекает сама себя или возвращается по ребру; поправьте обводку")
    return route, barriers


def smooth_route(bm,route,tree,iterations):
    """Fair the rim on the original skin while preventing adjacent face flips."""
    vertices=[bm.verts[i] for i in route]
    originals=[v.co.copy() for v in vertices]
    limits=[]
    for vertex in vertices:
        lengths=sorted(e.calc_length() for e in vertex.link_edges)
        limits.append(lengths[len(lengths)//2]*.8 if lengths else 0)
    reference={face:face.normal.copy() for vertex in vertices for face in vertex.link_faces}
    for _ in range(iterations):
        for factor in (.5,-.53):
            coordinates=[v.co.copy() for v in vertices]
            targets=[]
            for i,point in enumerate(coordinates):
                candidate=point+((coordinates[i-1]+coordinates[(i+1)%len(vertices)])*.5-point)*factor
                delta=candidate-originals[i]
                if delta.length>limits[i]:candidate=originals[i]+delta.normalized()*limits[i]
                targets.append(tree.find_nearest(candidate)[0])
            for vertex,target in zip(vertices,targets):
                before=vertex.co.copy()
                for fraction in (1.,.5,.25,.125,0.):
                    vertex.co=tree.find_nearest(before.lerp(target,fraction))[0]
                    valid=True
                    for face in vertex.link_faces:
                        points=[v.co for v in face.verts];origin=points[0]
                        area=sum(((a-origin).cross(b-origin) for a,b in zip(points,points[1:]+points[:1])),Vector())
                        if area.dot(reference[face])<=1e-15:valid=False;break
                    if valid:break
    bm.normal_update()


def surface_graph(mesh,loops,require_split=True,smoothing=None,modes=None,prepared_skin=None):
    from . import progress
    progress.report(5,'Маршрут обводки на сетке')
    if modes and 'LINE' in modes:
        from .linecuts import surface_graph as embedded_graph
        return embedded_graph(mesh,loops,require_split,smoothing,modes,prepared_skin=prepared_skin)
    return _polygon_graph(mesh,loops,require_split,smoothing)


def _polygon_graph(mesh, loops, require_split=True,smoothing=None):
    """Bind to faces, refine only coarse neighbourhoods, then route on edges."""
    scale = extent(mesh)
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        tree = mesh_bvh(mesh)
        source_tree=tree
        projected = []
        for points in loops:
            points = clean_loop(points, scale*1e-8)
            validate_simple_loop(points,scale*1e-7)
            span = max((a-b).length for a in points for b in points) if len(points)<100 else scale
            spacing = max(min(scale/250, span/40), scale/4000)
            projected.append([tree.find_nearest(p)[0] for p in sample_closed(points, spacing)])
        # A point on the middle of a large polygon can be far from every vertex.
        # Refine the local skin instead of mistaking vertex distance for distance
        # to the surface. Subdividing shared edges also updates adjacent faces.
        for _ in range(3):
            bm.faces.ensure_lookup_table(); bm.faces.index_update()
            tree = BVHTree.FromBMesh(bm)
            hits = {tree.find_nearest(p)[2] for loop in projected for p in loop}
            faces = {bm.faces[i] for i in hits if i is not None}
            ngons=[face for face in faces if len(face.verts)>4]
            if ngons:
                bmesh.ops.triangulate(bm,faces=ngons)
                continue
            target = max(scale/250, min(max((p-loop[0]).length for p in loop) for loop in projected)/25)
            edges = {e for f in faces for e in f.edges if e.calc_length()>target*2}
            if not edges: break
            cuts = min(24, max(1, int(max(e.calc_length() for e in edges)/target)-1))
            bmesh.ops.subdivide_edges(bm, edges=list(edges), cuts=cuts, use_grid_fill=True)
        bm.normal_update()
        bm.verts.ensure_lookup_table(); bm.edges.ensure_lookup_table(); bm.faces.ensure_lookup_table()
        bm.verts.index_update(); bm.edges.index_update(); bm.faces.index_update()
        tree = KDTree(len(bm.verts))
        for v in bm.verts: tree.insert(v.co, v.index)
        tree.balance()
        routes, barriers, used = [], set(), set()
        for index, points in enumerate(projected, 1):
            try: route, edges = route_closed(bm, points, tree, scale)
            except GeometryError as error:
                error.outline_index=index-1;error.args=(f'Контур {index}: {error}',);raise
            if used.intersection(route):
                conflicts=used.intersection(route)
                raise GeometryError('Обводки касаются друг друга; раздвиньте границы',
                                    polygons=[[v.co for v in f.verts] for i in conflicts for f in bm.verts[i].link_faces])
            routes.append(route); barriers.update(edges); used.update(route)
        groups = face_groups(bm, barriers)
        if require_split and len(groups)<=len(face_groups(bm,set())):
            raise connected_outline_error(bm,routes,barriers)
        if smoothing:
            for route,iterations in zip(routes,smoothing):
                if iterations:smooth_route(bm,route,source_tree,iterations)
        return bm, routes, groups
    except Exception:
        bm.free()
        raise


def seam_owners(bm,routes,groups):
    """Each loop must border the same two parts from start to finish."""
    for index,route in enumerate(routes):
        edges=[bm.edges.get((bm.verts[a],bm.verts[b])) for a,b in zip(route,route[1:]+route[:1])]
        pairs=[]
        for edge in edges:
            if edge is None or len(edge.link_faces)!=2:
                pairs.append(None)
                continue
            a,b=(face.index for face in edge.link_faces)
            ids=frozenset(i for i,group in enumerate(groups) if a in group or b in group)
            pairs.append(ids if len(ids)==2 else None)
        if pairs and pairs[0] is not None and all(pair==pairs[0] for pair in pairs):
            continue
        broken=[edge for edge,pair in zip(edges,pairs) if pair is None or pair!=pairs[0]]
        error=GeometryError('На отмеченном участке у обводки нет двух непрерывных сторон',
                            segments=[[v.co for v in edge.verts] for edge in broken if edge is not None])
        error.outline_index=index
        raise error


def surface_split(mesh, loops,patch_items=None,prepared_graph=None,patch_factory=None):
    from . import progress
    scale = extent(mesh)
    with progress.span(0,35):
        bm, routes, groups = prepared_graph or surface_graph(mesh, loops,smoothing=[i.surface_smoothing for i in patch_items] if patch_items else None,
                                                        modes=[i.surface_cut_mode for i in patch_items] if patch_items else None)
    created = []
    try:
        from . import caps
        if patch_factory is None:
            seam_owners(bm,routes,groups)
        patches=[]
        for i,route in enumerate(routes):
            start=35+37*i/len(routes)
            end=35+37*(i+1)/len(routes)
            progress.report(start,f'Проверка стыка {i+1}/{len(routes)}')
            ring=[bm.verts[idx].co.copy() for idx in route]
            try:
                patch=caps.read(patch_items[i],ring) if patch_items else None
                if patch is None and patch_items and patch_items[i].surface and patch_items[i].surface.get('contour_deformed'):
                    patch=caps.retarget(patch_items[i],ring,base=caps.for_graph(mesh,bm,route,groups))
                if patch is not None:caps.validate(mesh,patch)
                with progress.span(start,end):
                    patches.append(patch or (patch_factory(ring) if patch_factory else caps.for_graph(mesh,bm,route,groups)))
            except GeometryError as error:
                error.outline_index=i;raise
        source_defects=sum(not e.is_manifold for e in bm.edges)
        repair_winding=bool(source_defects) or any(not e.is_contiguous for e in bm.edges)
        for index,group in enumerate(sorted(groups, key=len, reverse=True)):
            progress.report(72+26*index/len(groups),f'Замыкание детали {index+1}/{len(groups)}')
            part = bm.copy()
            try:
                part.verts.ensure_lookup_table()
                part.faces.ensure_lookup_table()
                refs = list(part.verts)
                bmesh.ops.delete(part, geom=[f for f in part.faces if f.index not in group], context='FACES_ONLY')
                wires = [e for e in part.edges if not e.link_faces]
                if wires:
                    bmesh.ops.delete(part, geom=wires, context='EDGES')
                for route,patch in zip(routes,patches):
                    ring = [refs[idx] for idx in route]
                    if not all(v.is_valid and v.link_faces for v in ring):
                        continue
                    # Only cap when this group owns a full boundary cycle.
                    if not all(any(e.is_boundary and e.other_vert(a) == b for e in a.link_edges)
                               for a, b in zip(ring, ring[1:]+ring[:1])):
                        continue
                    caps.attach(part,ring,patch)
                loose = [v for v in part.verts if not v.link_faces]
                if loose:
                    bmesh.ops.delete(part, geom=loose, context='VERTS')
                # Previously cut inputs can contain small inconsistent patches
                # of face winding. A Boolean may otherwise keep the complement
                # of a large body even though the new seam is closed.
                if repair_winding:bmesh.ops.recalc_face_normals(part,faces=list(part.faces))
                part.normal_update()
                if sum(not e.is_manifold for e in part.edges)>source_defects:
                    broken=[e for e in part.edges if not e.is_manifold]
                    raise GeometryError('Поверхность реза не замкнула деталь; измените обводку или сбросьте деформацию',
                                        segments=[[v.co for v in e.verts] for e in broken],
                                        polygons=[[v.co for v in f.verts] for e in broken for f in e.link_faces])
                output = bpy.data.meshes.new("Контур · деталь")
                part.to_mesh(output)
                for material in mesh.materials:
                    output.materials.append(material)
                output.update()
                created.append(output)
            finally:
                part.free()
        return created, [[bm.verts[idx].co.copy() for idx in route] for route in routes]
    except Exception:
        for item in created:
            bpy.data.meshes.remove(item)
        raise
    finally:
        bm.free()


def plane_split(mesh, origin, normal, gap=0.):
    scale, normal = extent(mesh), Vector(normal).normalized()
    distances = [(v.co-origin).dot(normal) for v in mesh.vertices]
    if min(distances) >= -scale*1e-7 or max(distances) <= scale*1e-7:
        return []
    parts = []
    try:
        for sign in (-1, 1):
            bm = bmesh.new()
            try:
                bm.from_mesh(mesh)
                point = origin + normal*(sign*gap*.5)
                bmesh.ops.bisect_plane(bm, geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
                                       dist=scale*1e-7, plane_co=point, plane_no=normal,
                                       clear_inner=sign > 0, clear_outer=sign < 0)
                edges = [e for e in bm.edges if e.is_boundary and
                         all(abs((v.co-point).dot(normal)) < scale*1e-5 for v in e.verts)]
                if edges:
                    caps = bmesh.ops.holes_fill(bm, edges=edges, sides=0)['faces']
                    bmesh.ops.triangulate(bm, faces=caps)
                if not bm.faces:
                    raise GeometryError("Зазор плоскости поглотил деталь")
                bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
                result = bpy.data.meshes.new("Контур · плоскость")
                bm.to_mesh(result)
                for material in mesh.materials:
                    result.materials.append(material)
                result.update()
                parts.append(result)
            finally:
                bm.free()
        return parts
    except Exception:
        for result in parts:
            bpy.data.meshes.remove(result)
        raise


def mesh_metrics(mesh):
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        return {"faces":len(bm.faces), "vertices":len(bm.verts),
                "boundary":sum(e.is_boundary for e in bm.edges),
                "nonmanifold":sum(not e.is_manifold for e in bm.edges),
                "volume":abs(bm.calc_volume(signed=True))}
    finally:
        bm.free()


def boolean_ready(mesh):
    """Remove sub-print-tolerance degeneracy from a disposable Boolean input."""
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        tolerance=extent(mesh)*1e-7
        bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=tolerance)
        bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=tolerance)
        bmesh.ops.triangulate(bm,faces=list(bm.faces))
        result=bpy.data.meshes.new('Контур · вход Boolean')
        bm.to_mesh(result)
        for material in mesh.materials:result.materials.append(material)
        result.update()
        return result
    finally:bm.free()


def clean_boolean_seams(mesh,original=None,tool=None):
    """Heal only microscopic numerical seams in a newly computed result."""
    bm=bmesh.new()
    try:
        original_boundaries=[]
        if original is not None:
            source=bmesh.new()
            try:
                source.from_mesh(original)
                original_boundaries=[(e.verts[0].co.copy(),e.verts[1].co.copy()) for e in source.edges if e.is_boundary]
            finally:source.free()
        bounds=None
        if tool is not None:
            margin=extent(tool)*.1
            bounds=(Vector(tuple(min(v.co[i] for v in tool.vertices)-margin for i in range(3))),
                    Vector(tuple(max(v.co[i] for v in tool.vertices)+margin for i in range(3))))
        bm.from_mesh(mesh)
        tolerance=extent(mesh)*1e-6
        bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=tolerance)
        bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=tolerance)
        wires=[e for e in bm.edges if not e.link_faces]
        if wires:bmesh.ops.delete(bm,geom=wires,context='EDGES')
        remaining={e for e in bm.edges if e.is_boundary}
        while remaining:
            start=remaining.pop();group={start};stack=[start]
            while stack:
                current=stack.pop()
                for v in current.verts:
                    for edge in v.link_edges:
                        if edge in remaining:
                            remaining.remove(edge);group.add(edge);stack.append(edge)
            vertices={v for edge in group for v in edge.verts}
            old_boundary=any(all(segment_distance(v.co,a,b)<tolerance*10 for v in edge.verts)
                             for edge in group for a,b in original_boundaries)
            numerical_gap=len(group)<=64 and all((a.co-b.co).length<tolerance*20 for a in vertices for b in vertices)
            local_missing_polygon=(bounds is not None and len(group)<=12 and not old_boundary and
                                   all(all(bounds[0][i]<=v.co[i]<=bounds[1][i] for i in range(3)) for v in vertices))
            if not old_boundary and (numerical_gap or local_missing_polygon):
                bmesh.ops.holes_fill(bm,edges=list(group),sides=0)
        bm.normal_update();bm.to_mesh(mesh);mesh.update()
    finally:bm.free()
