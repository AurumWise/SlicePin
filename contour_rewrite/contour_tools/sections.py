# SPDX-License-Identifier: GPL-3.0-or-later
"""Area-weighted centres and local available sizes of the material section."""
from math import sqrt
import bpy
from mathutils import Vector
from . import geometry as geo
from .projections import world_matrix, source_corners,finite_plane


def polygon(points):
    origin=points[0]
    normal=sum(((a-origin).cross(b-origin) for a,b in zip(points,points[1:]+points[:1])),Vector()).normalized()
    if normal.length<.5:raise geo.GeometryError('Контур не имеет площади')
    u=(points[1]-origin).normalized();v=normal.cross(u).normalized()
    coords=[Vector(((p-origin).dot(u),(p-origin).dot(v))) for p in points]
    cross=[a.x*b.y-b.x*a.y for a,b in zip(coords,coords[1:]+coords[:1])]
    area=sum(cross)
    if abs(area)<1e-12:raise geo.GeometryError('Контур не имеет площади')
    center=sum(((a+b)*c for a,b,c in zip(coords,coords[1:]+coords[:1],cross)),Vector((0,0)))/(3*area)
    def inside(p):
        parity=False
        for a,b in zip(coords,coords[1:]+coords[:1]):
            if (a.y>p.y)!=(b.y>p.y) and p.x<(b.x-a.x)*(p.y-a.y)/(b.y-a.y)+a.x:parity=not parity
        return parity
    def radius(p):return min(geo.segment_distance(p,a,b) for a,b in zip(coords,coords[1:]+coords[:1]))
    if not inside(center):
        lo=Vector((min(p.x for p in coords),min(p.y for p in coords)))
        hi=Vector((max(p.x for p in coords),max(p.y for p in coords)))
        candidates=[lo+Vector(((hi.x-lo.x)*i/40,(hi.y-lo.y)*j/40)) for i in range(1,40) for j in range(1,40)]
        candidates=[p for p in candidates if inside(p)]
        if not candidates:raise geo.GeometryError('Нет места для шипа внутри контура')
        center=max(candidates,key=radius)
    return origin+u*center.x+v*center.y,normal,u,radius(center)


def section(item,source,context):
    from .workflow import outlines_world
    if item.kind=='SURFACE':return polygon(outlines_world(item))
    matrix=world_matrix(item.helper)
    if item.kind=='PLANE' and not finite_plane(item):
        origin=matrix.translation
        u=(matrix.to_3x3()@Vector((1,0,0))).normalized()
        normal=(matrix.to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
        d=normal.cross(u).normalized()
        values=[(c-origin).dot(u) for c in source_corners(source)]
        lo,hi=min(values),max(values)
        path=[origin+u*(lo+(hi-lo)*(i+.5)/193) for i in range(193)]
        camera=None
    else:
        from .projections import frame
        raw=outlines_world(item)
        _,_,_,d,camera=frame(item,raw)
        cumulative=[0.]
        for a,b in zip(raw,raw[1:]):cumulative.append(cumulative[-1]+(b-a).length)
        path=[];idx=0
        for i in range(193):
            # Cell centres avoid a symmetric plane's sample landing exactly
            # on a silhouette edge, which can bias the fitted pin by one row.
            distance=cumulative[-1]*((i+.5)/193 if finite_plane(item) else i/192)
            while idx<len(raw)-2 and cumulative[idx+1]<distance:idx+=1
            path.append(raw[idx].lerp(raw[idx+1],(distance-cumulative[idx])/max(cumulative[idx+1]-cumulative[idx],1e-12)))
        if not item.perspective:camera=None
    mesh=geo.snapshot(source,context.evaluated_depsgraph_get())
    try:
        tree=geo.mesh_bvh(mesh);scale=geo.extent(mesh);epsilon=scale*1e-6
        step=sum((b-a).length for a,b in zip(path,path[1:]))/192
        nodes=[];rows=[];parents=[]
        def root(i):
            while parents[i]!=i:parents[i]=parents[parents[i]];i=parents[i]
            return i
        for row,p in enumerate(path):
            direction=(p-camera).normalized() if camera is not None else d
            cursor=p-direction*scale*3;hits=[]
            for _ in range(128):
                hit=tree.ray_cast(cursor,direction)[0]
                if hit is None:break
                hits.append((hit-p).dot(direction));cursor=hit+direction*epsilon
            current=[]
            for a,b in zip(hits[::2],hits[1::2]):
                if b-a<epsilon:continue
                i=len(nodes);nodes.append((row,a,b));parents.append(i);current.append(i)
                for j in rows[-1] if rows else []:
                    _,aa,bb=nodes[j]
                    if min(b,bb)>max(a,aa):parents[root(i)]=root(j)
            rows.append(current)
        if not nodes:raise geo.GeometryError('В разрезе нет геометрии для шипа')
        groups={}
        for i,node in enumerate(nodes):groups.setdefault(root(i),[]).append(node)
        chosen=max(groups.values(),key=lambda g:sum(b-a for _,a,b in g))
        weight=sum(b-a for _,a,b in chosen)
        position=sum(row*(b-a) for row,a,b in chosen)/weight
        depth=sum((a+b)*.5*(b-a) for _,a,b in chosen)/weight
        row=int(round(position))
        available=[n for n in chosen if n[0]==row]
        if not available:
            row=min(chosen,key=lambda n:abs(n[0]-position))[0]
            available=[n for n in chosen if n[0]==row]
            position=float(row)
        _,a,b=min(available,key=lambda n:abs((n[1]+n[2])*.5-depth))
        if not a<depth<b:depth=(a+b)*.5
        left=min(191,int(position));fraction=position-left
        p=path[left].lerp(path[left+1],fraction)
        direction=(p-camera).normalized() if camera is not None else d
        tangent=(path[min(192,left+1)]-path[max(0,left-1)]).normalized()
        normal=tangent.cross(direction).normalized()
        edges=[Vector((r*step,t)) for r,a,b in chosen for t in (a,b)]
        first=min(n[0] for n in chosen);last=max(n[0] for n in chosen)
        radius=min(min((Vector((position*step,depth))-q).length for q in edges),
                   max(step,(position-first+.5)*step),max(step,(last-position+.5)*step))
        return p+direction*depth,normal,tangent,radius
    finally:bpy.data.meshes.remove(mesh)


def dimensions(item,source,context,preset='MEDIUM'):
    center,normal,tangent,radius=section(item,source,context)
    width=radius*{'SMALL':.32,'MEDIUM':.44,'LARGE':.6}[preset]
    mesh=geo.snapshot(source,context.evaluated_depsgraph_get())
    try:
        tree=geo.mesh_bvh(mesh);epsilon=geo.extent(mesh)*1e-6
        distances=[tree.ray_cast(center+normal*epsilon*sign,normal*sign)[3] for sign in (-1,1)]
        available=min(d for d in distances if d is not None) if any(d is not None for d in distances) else width
        length=min(width*1.5,available*1.4)
    finally:bpy.data.meshes.remove(mesh)
    return center,normal,tangent,max(width,epsilon*10),max(length,epsilon*10)
