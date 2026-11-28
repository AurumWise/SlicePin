# SPDX-License-Identifier: GPL-3.0-or-later
"""Adaptive signed-distance shells for patches wrapping around several axes.

The inner wall is an isosurface of distance to the source skin; no projection
plane, global extrusion direction or crossing normal columns are used.
"""
from math import ceil,log2,atan2,sqrt
import bpy,bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree
from . import geometry as geo

CORNERS=((0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1))
TETS=((0,1,2,6),(0,2,3,6),(0,3,7,6),(0,7,4,6),(0,4,5,6),(0,5,1,6))
EDGES=((0,1),(0,2),(0,3),(1,2),(1,3),(2,3))


def shells(bm,group,boundary,depth,clearance,bottom_gap,floor):
    bm.normal_update();tree=BVHTree.FromBMesh(bm)
    lo=Vector(tuple(min(v.co[i] for v in bm.verts) for i in range(3)))
    hi=Vector(tuple(max(v.co[i] for v in bm.verts) for i in range(3)))
    span=max(hi-lo)
    desired=min(depth/5,max(clearance/2,span/240)) if clearance else depth/6
    margin=max(depth*.25,desired*3,clearance*2)
    side=span+margin*2
    level=max(4,min(7,int(ceil(log2(side/max(desired,span/450))))))
    size=2**level;step=side/size
    origin=(lo+hi)*.5-Vector((side*.5,)*3)
    lift=max(step*1.1,depth*.04)
    segments=[(e.verts[0].co.copy(),e.verts[1].co.copy()) for e in boundary]
    spacing=max(step*.5,span/3000)
    samples=[]
    for index,(a,b) in enumerate(segments):
        n=max(1,int((b-a).length/spacing)+1)
        samples.extend((a.lerp(b,j/n),index) for j in range(n+1))
    kd=KDTree(len(samples))
    for i,(point,_) in enumerate(samples):kd.insert(point,i)
    kd.balance()
    cache={}
    def point(key):return origin+Vector(key)*step
    def fields(key):
        known=cache.get(key)
        if known is not None:return known
        p=point(key);hit,normal,index,distance=tree.find_nearest(p)
        inward=distance if (p-hit).dot(normal)<0 else -distance
        near=kd.find_n(hit,4)
        lateral=min(geo.segment_distance(hit,*segments[samples[i][1]]) for _,i,_ in near)
        if index not in group:lateral=-lateral
        values=(min(inward,depth-inward,lateral),
                min(inward+lift,depth+bottom_gap-inward,lateral+clearance))
        values=tuple(-step*1e-6 if abs(v)<step*1e-6 else v for v in values)
        cache[key]=values
        return values
    vertices=[[],[]];faces=[[],[]];edge_cache=[{},{}];position_cache=[{},{}];face_cache=[set(),set()]
    def crossing(a,b,fa,fb,which):
        key=tuple(sorted((a,b)))
        previous=edge_cache[which].get(key)
        if previous is not None:return previous
        p=point(a).lerp(point(b),fa/(fa-fb))
        spatial=tuple(round(v/(step*1e-5)) for v in p)
        index=position_cache[which].get(spatial)
        if index is None:
            index=len(vertices[which]);vertices[which].append(tuple(p));position_cache[which][spatial]=index
        edge_cache[which][key]=index
        return index
    def polygon(tet,which):
        values=[fields(key)[which] for key in tet]
        if min(values)>0 or max(values)<0:return
        refs=[]
        for a,b in EDGES:
            if (values[a]>0)!=(values[b]>0):refs.append(crossing(tet[a],tet[b],values[a],values[b],which))
        refs=list(dict.fromkeys(refs))
        if len(refs)<3:return
        positive=[point(key) for key,v in zip(tet,values) if v>0]
        negative=[point(key) for key,v in zip(tet,values) if v<0]
        normal=(sum(negative,Vector())/len(negative)-sum(positive,Vector())/len(positive)).normalized()
        u=normal.orthogonal().normalized();v=normal.cross(u)
        center=sum((Vector(vertices[which][i]) for i in refs),Vector())/len(refs)
        refs.sort(key=lambda i:atan2((Vector(vertices[which][i])-center).dot(v),(Vector(vertices[which][i])-center).dot(u)))
        key=tuple(sorted(refs))
        if key in face_cache[which]:return
        face_cache[which].add(key)
        faces[which].append(tuple(refs))
    def visit(base,width):
        # Both fields are minima of local distance fields. This conservative
        # radius prunes cells far from either shell while retaining thin regions.
        center=tuple(base[i]+width*.5 for i in range(3))
        radius=width*step*sqrt(3)*2
        values=fields(center)
        if all(abs(v)>radius for v in values):return
        if width>1:
            half=width//2
            for offset in CORNERS:visit(tuple(base[i]+offset[i]*half for i in range(3)),half)
        else:
            keys=[tuple(base[i]+corner[i] for i in range(3)) for corner in CORNERS]
            for tet in TETS:
                corners=[keys[i] for i in tet]
                polygon(corners,0);polygon(corners,1)
    visit((0,0,0),size)
    outputs=[]
    try:
        for which in (0,1):
            result=bpy.data.meshes.new('Контур · вставка по оболочке' if which==0 else 'Контур · объём по оболочке')
            outputs.append(result);result.from_pydata(vertices[which],[],faces[which])
            work=bmesh.new()
            try:
                work.from_mesh(result)
                initial_defects=sum(not e.is_manifold for e in work.edges)
                bmesh.ops.remove_doubles(work,verts=list(work.verts),dist=step*1e-5)
                weld_defects=sum(not e.is_manifold for e in work.edges)
                bmesh.ops.dissolve_degenerate(work,edges=list(work.edges),dist=step*1e-6)
                remaining={e for e in work.edges if e.is_boundary}
                while remaining:
                    edge=remaining.pop();group_edges={edge};queue=[edge]
                    while queue:
                        current=queue.pop()
                        for vertex in current.verts:
                            for nxt in vertex.link_edges:
                                if nxt in remaining:remaining.remove(nxt);group_edges.add(nxt);queue.append(nxt)
                    points=[v.co for e in group_edges for v in e.verts]
                    if len(group_edges)<=16 and max((a-b).length for a in points for b in points)<step*3:
                        bmesh.ops.holes_fill(work,edges=list(group_edges),sides=0)
                bmesh.ops.recalc_face_normals(work,faces=list(work.faces))
                if work.calc_volume(signed=True)<0:bmesh.ops.reverse_faces(work,faces=list(work.faces))
                bmesh.ops.triangulate(work,faces=list(work.faces))
                work.to_mesh(result)
            finally:work.free()
            result.update();result['contour_distance_resolution']=step
            metrics=geo.mesh_metrics(result)
            if not metrics['faces'] or metrics['nonmanifold']:
                print('Contour distance shell topology',which,'step',step,'initial',initial_defects,'weld',weld_defects,'final',metrics,flush=True)
                raise geo.GeometryError('Не удалось замкнуть объём криволинейного паза; увеличьте глубину или поправьте контур')
        return tuple(outputs)
    except Exception:
        for result in outputs:bpy.data.meshes.remove(result)
        raise
