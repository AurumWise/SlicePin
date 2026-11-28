# SPDX-License-Identifier: GPL-3.0-or-later
"""Native planar intersections, restricted to the drawn endpoint rays."""
from collections import defaultdict
import bmesh
from . import geometry as geo


def keep_uncut_islands(bm,routes,groups):
    """Uncut loose shells stay in the main body, as in the original object."""
    adjacent={f.index for route in routes for i in route for f in bm.verts[i].link_faces}
    touched=[g for g in groups if not adjacent.isdisjoint(g)]
    untouched=[g for g in groups if adjacent.isdisjoint(g)]
    if touched and untouched:
        original_host=max(touched,key=lambda g:sum(bm.faces[i].calc_area() for i in g));host=original_host.copy()
        for g in untouched:host.update(g)
        return [host if g is original_host else g for g in touched]
    return groups


def graph(mesh,item,source):
    from .projectedcuts import Curtain
    from .meshprep import remove_duplicate_faces
    field=Curtain(item,source)
    origin,normal,limits=field.planes(0)
    epsilon=geo.extent(mesh)*1e-7
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        remove_duplicate_faces(bm)
        cut=bmesh.ops.bisect_plane(bm,geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
                                   dist=epsilon,plane_co=origin,plane_no=normal)
        bm.normal_update()
        barriers=set()
        for e in cut['geom_cut']:
            if not isinstance(e,bmesh.types.BMEdge) or not e.is_valid or len(e.link_faces)!=2:continue
            if any(abs((v.co-origin).dot(normal))>epsilon*4 for v in e.verts):continue
            # An edge on a tangential/coplanar skin face does not divide solid.
            signs=[(f.calc_center_median()-origin).dot(normal) for f in e.link_faces]
            if min(signs)>=-epsilon or max(signs)<=epsilon:continue
            states=[all((v.co-p).dot(n)>=-epsilon*n.length for p,n in limits) for v in e.verts]
            if all(states):barriers.add(e)
            elif any(states):
                raise geo.GeometryError('Штрих обрывается внутри модели. Продлите его концы до пустого места',
                                        segments=[[v.co for v in e.verts]])
        if not barriers:
            bm.free();return None,[],[],field
        adjacent=defaultdict(list)
        for e in barriers:
            for v in e.verts:adjacent[v].append(e)
        bad=[v for v,edges in adjacent.items() if len(edges)!=2]
        if bad:
            raise geo.GeometryError('Штрих обрывается внутри модели. Продлите его концы до пустого места',
                                    segments=[[v.co for v in e.verts] for v in bad for e in adjacent[v]])
        bm.verts.index_update();bm.edges.index_update();bm.faces.index_update()
        bm.verts.ensure_lookup_table();bm.faces.ensure_lookup_table()
        remaining=set(barriers);routes=[]
        while remaining:
            e=remaining.pop();start=e.verts[0];v=start;route=[]
            while True:
                route.append(v.index);remaining.discard(e);v=e.other_vert(v)
                if v==start:break
                e=next(x for x in adjacent[v] if x!=e)
            routes.append(route)
        groups=geo.face_groups(bm,{e.index for e in barriers})
        if len(groups)<=len(geo.face_groups(bm,set())):
            raise geo.GeometryError('Штрих не отделил часть модели. Проведите его через все места соединения')
        return bm,routes,keep_uncut_islands(bm,routes,groups),field
    except Exception:
        bm.free();raise
