# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera cuts partition skin faces along mesh edges, keeping a shared cap."""
import bmesh
from mathutils import Vector
from . import geometry as geo,projections,caps


class Field:
    def __init__(self,item,source):
        self.item=item;self.cache={}
        if item.kind=='PLANE':
            matrix=projections.world_matrix(item.helper)
            self.origin=matrix.translation
            self.normal=(matrix.to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
        else:
            from .workflow import outlines_world
            self.values=projections.partition_outline(item,outlines_world(item),source)
            origin,u,v,d,camera,polygon,_=self.values
            self.segments=list(zip(polygon,polygon[1:]+polygon[:1]))

    def screen(self,p):
        origin,u,v,d,camera,_,_=self.values
        if self.item.perspective:
            ray=p-camera;divisor=ray.dot(d)
            if abs(divisor)<1e-12:raise geo.GeometryError('Модель пересекает плоскость камеры; измените вид')
            p=camera+ray*((origin-camera).dot(d)/divisor)
        return Vector(((p-origin).dot(u),(p-origin).dot(v)))

    def __call__(self,p):
        key=tuple(p)
        if key in self.cache:return self.cache[key]
        if self.item.kind=='PLANE':value=(p-self.origin).dot(self.normal)
        else:
            q=self.screen(p);inside=False
            for a,b in self.segments:
                if (a.y>q.y)!=(b.y>q.y) and q.x<(b.x-a.x)*(q.y-a.y)/(b.y-a.y)+a.x:inside=not inside
            value=min(geo.segment_distance(q,a,b) for a,b in self.segments)*(-1 if inside else 1)
        self.cache[key]=value
        return value

    def patch(self,ring):
        patch=caps.make_patch(ring)
        positions,_,count=patch
        if self.item.kind=='PLANE':
            for i in range(count,len(positions)):
                p=positions[i];positions[i]=p-self.normal*(p-self.origin).dot(self.normal)
        else:
            from .workflow import outlines_world
            _,u,v,d,camera,path,corners,_=projections.xy_projection(self.item,outlines_world(self.item),self.item.source)
            origin=self.values[0]
            for i in range(count,len(positions)):
                p=positions[i];q=self.screen(p)
                def nearest(a,b):
                    delta=b-a;t=max(0.,min(1.,(q-a).dot(delta)/max(delta.length_squared,1e-30)))
                    return a+delta*t
                target=min((nearest(a,b) for a,b in zip(path,path[1:])),key=lambda x:(x-q).length_squared)
                # Use the same projection origin as xy_projection, including its
                # simplified-stroke origin; partition_outline shares that frame.
                point=origin+u*target.x+v*target.y;depth=(p-origin).dot(d)
                if self.item.perspective:
                    ray=point-camera;point=camera+ray*((depth+(origin-camera).dot(d))/ray.dot(d))
                else:point+=d*depth
                positions[i]=point
        return patch


def graph(mesh,item,source):
    field=Field(item,source);bm=bmesh.new()
    try:
        bm.from_mesh(mesh);target=geo.extent(mesh)/48
        for _ in range(2):
            faces=[]
            for face in bm.faces:
                values=[field(v.co) for v in face.verts]
                longest=max(e.calc_length() for e in face.edges)
                if min(values)<=0<=max(values) or min(abs(v) for v in values)<longest*.65:faces.append(face)
            edges={e for f in faces for e in f.edges if e.calc_length()>target*2}
            if not edges:break
            cuts=min(6,max(1,int(max(e.calc_length() for e in edges)/target)-1))
            bmesh.ops.subdivide_edges(bm,edges=list(edges),cuts=cuts,use_grid_fill=True)
        bm.normal_update();bm.verts.index_update();bm.edges.index_update();bm.faces.index_update()
        bm.verts.ensure_lookup_table();bm.faces.ensure_lookup_table()
        sides={f:field(f.calc_center_median())>=0 for f in bm.faces}
        barriers={e for e in bm.edges if len(e.link_faces)==2 and sides[e.link_faces[0]]!=sides[e.link_faces[1]]}
        if not barriers:return bm,[],[],field
        adjacent={}
        for edge in barriers:
            for vertex in edge.verts:adjacent.setdefault(vertex,[]).append(edge)
        if any(len(edges)!=2 for edges in adjacent.values()):
            raise geo.GeometryError('Граница по полигонам ветвится; сдвиньте линию или выберите «По линии»')
        remaining=set(barriers);routes=[]
        while remaining:
            first=min(remaining,key=lambda e:e.index);start=first.verts[0];vertex=start;edge=first;route=[]
            while True:
                route.append(vertex.index);remaining.discard(edge);vertex=edge.other_vert(vertex)
                if vertex==start:break
                edge=next(e for e in adjacent[vertex] if e!=edge)
            routes.append(route)
        groups=geo.face_groups(bm,{e.index for e in barriers})
        return bm,routes,groups,field
    except Exception:
        bm.free();raise


def split(mesh,item,source):
    if item.kind=='CURVE':
        from .projectedcuts import split as finite_split
        return finite_split(mesh,item,source,polygons=True)
    bm,routes,groups,field=graph(mesh,item,source)
    if not routes:bm.free();return []
    parts,_=geo.surface_split(mesh,[],prepared_graph=(bm,routes,groups),patch_factory=field.patch)
    return parts


def preview(mesh,item,source):
    if item.kind=='CURVE':
        from .workflow import outlines_world
        return projections.curtain(item,outlines_world(item),source)
    bm,routes,_,field=graph(mesh,item,source)
    try:
        positions=[];faces=[]
        for route in routes:
            vertices,polygons,_=field.patch([bm.verts[i].co.copy() for i in route])
            offset=len(positions);positions.extend(vertices);faces.extend(tuple(i+offset for i in f) for f in polygons)
        if not faces:raise geo.GeometryError('Линия не пересекает модель')
        return positions,faces
    finally:bm.free()
