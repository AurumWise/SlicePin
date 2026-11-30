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


def constrain_to_solid(mesh,positions,faces,count,iterations=64):
    """Fit the smooth disk to the solid, with exactly fixed boundary vertices.

    Correct vertex, edge-midpoint and face-centroid contacts together. Projecting
    just the vertices can leave a triangle spanning air in a concave model.
    Corrections are distributed by the probe's barycentric weights, rather than
    pushing every skin vertex along its unrelated original normal.
    """
    from collections import defaultdict
    from .connectors import inside
    from . import progress
    tree=geo.mesh_bvh(mesh);eps=geo.extent(mesh)*1e-7
    positions=[p.copy() for p in positions]
    edges=sorted({tuple(sorted((a,b))) for face in faces for a,b in zip(face,face[1:]+face[:1])})
    moved=None
    unresolved=set()
    initial_contacts=None
    for step in range(iterations):
        check_cancel();corrections=defaultdict(list);cache={};bad=[]
        def outside(p):
            key=tuple(p)
            if key not in cache:
                near=tree.find_nearest(p)
                cache[key]=near[3]>eps*8 and not inside(tree,p,eps)
            return cache[key]
        def project(ids,weights):
            if moved is not None and ids not in unresolved and moved.isdisjoint(ids):
                return
            p=sum((positions[i]*w for i,w in zip(ids,weights)),Vector())
            if not outside(p):return
            active=[(i,w) for i,w in zip(ids,weights) if i>=count]
            bad.append(ids)
            if not active:return
            near,normal,_,_=tree.find_nearest(p)
            target=near-normal*(eps*24)
            if outside(target):target=near+normal*(eps*24)
            if outside(target):return
            delta=target-p;divisor=sum(w*w for _,w in active)
            for i,w in active:corrections[i].append(delta*(w/divisor))
        for i in range(count,len(positions)):project((i,),(1.,))
        check_cancel()
        for edge in edges:project(edge,(.5,.5))
        check_cancel()
        for face in faces:project(face,(1/3,)*3)
        report({'stage':'constraints','step':step,'contacts':len(bad)})
        if initial_contacts is None:
            initial_contacts=max(1,len(bad))
        progress.report(25+50*max(0,1-len(bad)/initial_contacts),'Посадка стыка внутрь модели')
        if not bad:return positions
        if not corrections:break
        moved=set(corrections)
        unresolved=set(bad)
        for i,values in corrections.items():positions[i]+=sum(values,Vector())/len(values)
    raise geo.GeometryError('Не удалось поместить гладкий стык внутри модели; уточните ближайшие узлы',
                            polygons=[[positions[i] for i in ids] for ids in bad if len(ids)==3],
                            segments=[[positions[i] for i in ids] for ids in bad if len(ids)==2])


def relax(mesh,patch,iterations=64):
    """Solve the complete harmonic disk, then enforce solid contact constraints.

    A handful of skin-normal steps leaves a dense skin patch crumpled. In
    particular, preserving every old triangle normal locks in those folds.
    The boundary-value solution is independent of that original roughness.
    """
    from .caps import check_patch,validate
    from . import progress
    progress.report(8,'Подготовка поверхности')
    positions,faces,count=fresh_interior(patch)
    bm=bmesh.new()
    try:
        refs=[bm.verts.new(p) for p in positions]
        for face in faces:bm.faces.new([refs[i] for i in face])
        bmesh.ops.triangulate(bm,faces=list(bm.faces));bm.verts.index_update()
        faces=[tuple(v.index for v in f.verts) for f in bm.faces]
    finally:bm.free()
    progress.report(15,'Сглаживание поверхности')
    target=harmonic_target(positions,faces,count)
    report({'stage':'target','vertices':len(target),'faces':len(faces)})
    progress.report(25,'Посадка стыка внутрь модели')
    fitted=constrain_to_solid(mesh,target,faces,count,iterations)
    result=check_patch((fitted,faces,count))
    # Never accept an unfinished or crumpled skin patch as a successful cap.
    progress.report(83,'Проверка формы и пересечений')
    validate(mesh,result)
    progress.report(100,'Стык проверен')
    return result


def from_graph(mesh,bm,route,groups):
    from .pockets import region_group
    from .caps import check_patch
    region,_=region_group(bm,[route],groups)
    faces=[bm.faces[i] for i in region]
    # A scanned skin can have a triangular fin attached along an otherwise
    # manifold interior edge. Its two free edges do not belong to the contour.
    # Euler characteristic alone cannot detect it (adding that flap changes
    # V-E+F by zero). It must not be copied into the contact disk. Remove only
    # unambiguous terminal fins from this face list, never from the source BMesh.
    rim={bm.edges.get((bm.verts[a],bm.verts[b])) for a,b in zip(route,route[1:]+route[:1])}
    while True:
        incidence={}
        for face in faces:
            for edge in face.edges:incidence[edge]=incidence.get(edge,0)+1
        fins={face for face in faces if len(face.verts)==3
              and sum(incidence[e]==1 and e not in rim for e in face.edges)==2
              and any(incidence[e]>2 for e in face.edges)}
        if not fins:break
        faces=[face for face in faces if face not in fins]
    if any(n>2 for n in incidence.values()):
        # Closed fragments can touch the wanted sheet along a non-manifold
        # edge. Find the sheet through ordinary edges, then verify its actual
        # boundary before using it. The original faces are untouched.
        remaining=set(faces)
        first_edge=min(rim,key=lambda edge:edge.index)
        start=next(face for face in first_edge.link_faces if face in remaining)
        sheet={start}
        queue=[start]
        while queue:
            face=queue.pop()
            for edge in face.edges:
                if incidence[edge]!=2 or edge in rim:
                    continue
                for neighbor in edge.link_faces:
                    if neighbor in remaining and neighbor not in sheet:
                        sheet.add(neighbor)
                        queue.append(neighbor)
        sheet_counts={}
        for face in sheet:
            for edge in face.edges:
                sheet_counts[edge]=sheet_counts.get(edge,0)+1
        if rim == {edge for edge,n in sheet_counts.items() if n==1} and max(sheet_counts.values())==2:
            faces=[face for face in faces if face in sheet]
    vertices={v for face in faces for v in face.verts};edges={e for face in faces for e in face.edges}
    final_incidence={}
    for face in faces:
        for edge in face.edges:
            final_incidence[edge]=final_incidence.get(edge,0)+1
    defects=[edge for edge,n in final_incidence.items() if n!=(1 if edge in rim else 2)]
    if defects:
        raise geo.GeometryError('В области стыка есть разрывы или сросшиеся оболочки исходной сетки',
                                segments=[[v.co for v in edge.verts] for edge in defects])
    if len(vertices)-len(edges)+len(faces)!=1:
        raise geo.GeometryError('Участок оболочки имеет сложную топологию. Для него не удалось построить один стык',
                                segments=[(bm.verts[a].co,bm.verts[b].co) for a,b in zip(route,route[1:]+route[:1])])
    boundary=[bm.verts[i] for i in route];order=boundary+sorted(vertices-set(boundary),key=lambda v:v.index)
    inverse={v:i for i,v in enumerate(order)}
    patch=check_patch(([v.co.copy() for v in order],[tuple(inverse[v] for v in face.verts) for face in faces],len(route)))
    return relax(mesh,patch)
