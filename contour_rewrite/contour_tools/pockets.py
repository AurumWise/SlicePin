# SPDX-License-Identifier: GPL-3.0-or-later
"""Closed surface patch -> a removable insert and its clearance envelope."""
import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from . import geometry as geo


def region_group(bm,routes,groups,seed=None):
    ring=[bm.verts[i] for i in routes[0]]
    boundary=[next(e for e in a.link_edges if e.other_vert(a)==b) for a,b in zip(ring,ring[1:]+ring[:1])]
    candidates=[g for g in groups if all(any(f.index in g for f in e.link_faces) for e in boundary)]
    if len(candidates)!=2:raise geo.GeometryError('Контур паза должен ограничивать один участок оболочки')
    if seed is not None:
        face=BVHTree.FromBMesh(bm).find_nearest(seed)[2]
        selected=[g for g in candidates if face in g]
        if not selected:raise geo.GeometryError('Щёлкните по области, ограниченной выбранным контуром')
        return selected[0],boundary
    return min(candidates,key=lambda g:sum(bm.faces[i].calc_area() for i in g)),boundary


def volumes(mesh, points, depth, clearance, bottom_gap, floor,seed=None,cut_mode='POLYGONS'):
    if depth<=0 or floor<=0 or min(clearance,bottom_gap)<0:
        raise geo.GeometryError('Проверьте глубину, зазор и остаток стенки')
    bm, routes, groups = geo.surface_graph(mesh,[points],modes=[cut_mode])
    outputs=[]
    try:
        group,boundary=region_group(bm,routes,groups,seed)
        faces=[bm.faces[i] for i in group]
        verts=sorted({v for f in faces for v in f.verts},key=lambda v:v.index)
        indices={v:i for i,v in enumerate(verts)}
        points=[v.co.copy() for v in verts]
        normals=[v.normal.normalized() for v in verts]
        tree=geo.mesh_bvh(mesh);epsilon=geo.extent(mesh)*1e-6
        for p,n in zip(points,normals):
            skin,face_normal,_,_=tree.find_nearest(p)
            inward=(n+face_normal).normalized()
            hit,_,_,distance=tree.ray_cast(skin-inward*epsilon*16,-inward)
            if hit is None or distance+epsilon*16<depth+bottom_gap+floor:
                raise geo.GeometryError('Паз выходит сквозь стенку: уменьшите глубину или остаток стенки')
        average=sum(normals,Vector()).normalized()
        if average.length<.5 or min(n.dot(average) for n in normals)<.2:
            from .offsets import shells
            curved=shells(bm,group,boundary,depth,clearance,bottom_gap,floor)
            for result in curved:
                for mat in mesh.materials:result.materials.append(mat)
            return curved
        top_faces=[tuple(indices[v] for v in f.verts) for f in faces]
        directed=[];displacements={}
        for edge in boundary:
            face=next(f for f in edge.link_faces if f.index in group)
            loop=next(l for l in face.loops if l.edge==edge)
            a,b=loop.vert,loop.link_loop_next.vert
            directed.append((indices[a],indices[b]))
            outward=(b.co-a.co).cross(face.normal).normalized()
            for v in (a,b):displacements.setdefault(indices[v],[]).append(outward)
        expanded=[p.copy() for p in points]
        for i,dirs in displacements.items():
            direction=sum(dirs,Vector()).normalized()
            miter=min(3.,1/max(.33,min(direction.dot(d) for d in dirs)))
            candidate=points[i]+direction*clearance*miter
            hit,n,_,_=tree.find_nearest(candidate)
            if n.dot(normals[i])<.5:
                raise geo.GeometryError('Зазор паза пересекает край поверхности')
            expanded[i]=hit
        for is_cavity in (False,True):
            top=expanded if is_cavity else points
            lift=max(epsilon*20,depth*.02) if is_cavity else 0.
            thickness=depth+bottom_gap if is_cavity else depth
            coords=[p+n*lift for p,n in zip(top,normals)]
            coords.extend(p-n*thickness for p,n in zip(top,normals))
            count=len(top)
            polys=top_faces+[tuple(i+count for i in reversed(f)) for f in top_faces]
            polys.extend((b,a,a+count,b+count) for a,b in directed)
            result=bpy.data.meshes.new('Контур · углубление' if is_cavity else 'Контур · вставка')
            outputs.append(result)
            result.from_pydata(coords,[],polys)
            work=bmesh.new()
            try:
                work.from_mesh(result)
                bmesh.ops.triangulate(work,faces=list(work.faces))
                bmesh.ops.recalc_face_normals(work,faces=list(work.faces))
                work.to_mesh(result)
            finally:work.free()
            for mat in mesh.materials:result.materials.append(mat)
            result.update()
            if geo.mesh_metrics(result)['nonmanifold']:
                raise geo.GeometryError('Не удалось замкнуть вставку по этому контуру')
        return tuple(outputs)
    except Exception:
        for result in outputs:bpy.data.meshes.remove(result)
        raise
    finally:bm.free()
