# SPDX-License-Identifier: GPL-3.0-or-later
"""A spatial disk guided by the bounded skin and constrained to the solid."""
import bmesh
from mathutils import Vector
from . import geometry as geo

CANCEL_TEST=None
PROGRESS=None


def report(value):
    if PROGRESS:PROGRESS(value)


def check_cancel():
    if CANCEL_TEST and CANCEL_TEST():raise InterruptedError('A newer contour revision is waiting')


def harmonic_target(positions,faces,count):
    """Three Dirichlet coordinates on the skin topology, without a flat chart."""
    import numpy as np
    edges={tuple(sorted((a,b))) for face in faces for a,b in zip(face,face[1:]+face[:1])}
    n=len(positions)-count
    if not n:return [p.copy() for p in positions]
    degree=np.zeros(n);rhs=np.zeros((n,3));rows=[];cols=[]
    coords=np.array([tuple(p) for p in positions],dtype=np.float64)
    for a,b in edges:
        for i,j in ((a,b),(b,a)):
            if i<count:continue
            degree[i-count]+=1
            if j<count:rhs[i-count]+=coords[j]
            else:rows.append(i-count);cols.append(j-count)
    rows=np.array(rows,dtype=np.int32);cols=np.array(cols,dtype=np.int32)
    def apply(values):
        return degree[:,None]*values-np.column_stack([np.bincount(rows,weights=values[cols,k],minlength=n) for k in range(3)])
    x=coords[count:].copy();residual=rhs-apply(x);z=residual/degree[:,None];direction=z.copy();rz=(residual*z).sum(axis=0)
    for iteration in range(900):
        if not iteration%32:check_cancel()
        product=apply(direction);denominator=(direction*product).sum(axis=0)
        alpha=np.divide(rz,denominator,out=np.zeros(3),where=np.abs(denominator)>1e-30)
        x+=direction*alpha;residual-=product*alpha
        if np.max(np.linalg.norm(residual/degree[:,None],axis=1))<1e-6:break
        z=residual/degree[:,None];next_rz=(residual*z).sum(axis=0)
        beta=np.divide(next_rz,rz,out=np.zeros(3),where=np.abs(rz)>1e-30)
        direction=z+direction*beta;rz=next_rz
    return [p.copy() for p in positions[:count]]+[Vector(p) for p in x]


def fresh_interior(patch):
    """A cap must not reuse a face or diagonal already present on the skin."""
    positions,faces,count=patch;positions=[p.copy() for p in positions]
    risky={tuple(sorted((a,b))) for face in faces for a,b in zip(face,face[1:]+face[:1])
           if a<count and b<count and abs(a-b) not in {1,count-1}}
    mids={}
    for a,b in risky:mids[(a,b)]=len(positions);positions.append((positions[a]+positions[b])*.5)
    output=[]
    for face in faces:
        edges=list(zip(face,face[1:]+face[:1]))
        if any(tuple(sorted(e)) in risky for e in edges) or all(i<count for i in face):
            center=len(positions);positions.append(sum((positions[i] for i in face),Vector())/len(face))
            for a,b in edges:
                mid=mids.get(tuple(sorted((a,b))))
                if mid is None:output.append((a,b,center))
                else:output.extend(((a,mid,center),(mid,b,center)))
        else:output.append(face)
    return positions,output,count


def relax(mesh,patch,iterations=20):
    """Move toward a harmonic disk, rejecting face motion across the shell."""
    from .connectors import inside
    from .caps import check_patch
    positions,faces,count=fresh_interior(patch)
    tree=geo.mesh_bvh(mesh);scale=geo.extent(mesh);eps=scale*1e-7
    bm=bmesh.new()
    try:
        refs=[bm.verts.new(p) for p in positions]
        for face in faces:bm.faces.new([refs[i] for i in face])
        bmesh.ops.triangulate(bm,faces=list(bm.faces));bm.verts.index_update();bm.normal_update()
        faces=[tuple(v.index for v in f.verts) for f in bm.faces]
        target=harmonic_target(positions,faces,count);interior=refs[count:]
        report({'stage':'target','vertices':len(refs),'faces':len(faces)})
        limits=[0.]*count+[sum(e.calc_length() for e in v.link_edges)/len(v.link_edges)*1.5 for v in interior]
        step_factor=.25
        for step in range(iterations if len(refs)<4000 else min(iterations,8)):
            check_cancel();before=[v.co.copy() for v in refs];normals={f:f.normal.copy() for f in bm.faces};cache={}
            def outside(p):
                key=tuple(p)
                if key not in cache:
                    near=tree.find_nearest(p);cache[key]=near[3]>eps*8 and not inside(tree,p,eps)
                return cache[key]
            if step==0:
                for v in interior:
                    p,n,_,_=tree.find_nearest(v.co)
                    v.co=p-n*min(scale*.0003,max(eps*16,limits[v.index]*.08))
            else:
                for vertex in interior:
                    i=vertex.index;delta=(target[i]-before[i])*.6;length=min(delta.length,limits[i]*step_factor)
                    if length<=eps:continue
                    direction=delta.normalized();origin=before[i]+direction*eps*16
                    if outside(origin):continue
                    hit,_,_,distance=tree.ray_cast(origin,direction,max(0.,length-eps*16))
                    vertex.co=before[i]+direction*(max(0.,distance+eps*8) if hit is not None else length)
            bm.normal_update();affected=set(bm.faces);bad=[]
            for turn in range(24):
                check_cancel();bad=[]
                for face in affected:
                    ps=[v.co for v in face.verts]
                    probes=ps+[sum(ps,Vector())/len(ps)]+[(a+b)*.5 for a,b in zip(ps,ps[1:]+ps[:1])]
                    flipped=normals[face].length>.5 and face.normal.dot(normals[face])<.05
                    if flipped or any(outside(p) for p in probes):bad.append(face)
                if not bad:break
                changed={v for f in bad for v in f.verts if v.index>=count and (v.co-before[v.index]).length>eps*.01}
                if not changed:break
                for v in changed:v.co=before[v.index]
                affected={f for v in changed for f in v.link_faces};bm.normal_update()
            if bad:
                # The previous entire disk was valid. Never accept a partially
                # restored trial just to finish an iteration.
                for v,point in zip(refs,before):v.co=point
                bm.normal_update()
                step_factor*=.25
            else:step_factor=min(1.,step_factor*1.3)
            report({'step':step,'restored':bool(bad),'factor':step_factor})
            if step_factor<.01:break
        result=([v.co.copy() for v in refs],faces,count)
        return check_patch(result)
    finally:bm.free()


def from_graph(mesh,bm,route,groups):
    from .pockets import region_group
    region,_=region_group(bm,[route],groups)
    faces=[bm.faces[i] for i in region]
    vertices={v for face in faces for v in face.verts};edges={e for face in faces for e in face.edges}
    if len(vertices)-len(edges)+len(faces)!=1:
        raise geo.GeometryError('Участок оболочки содержит отверстия; уточните границу стыка',
                                segments=[(bm.verts[a].co,bm.verts[b].co) for a,b in zip(route,route[1:]+route[:1])])
    boundary=[bm.verts[i] for i in route];order=boundary+sorted(vertices-set(boundary),key=lambda v:v.index)
    inverse={v:i for i,v in enumerate(order)}
    return relax(mesh,([v.co.copy() for v in order],[tuple(inverse[v] for v in face.verts) for face in faces],len(route)))
