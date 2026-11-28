# SPDX-License-Identifier: GPL-3.0-or-later
"""Finite open camera strokes: cut only where the drawn curtain meets skin."""
from bisect import bisect_right
from collections import defaultdict
import bpy
import bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from . import geometry as geo,projections,caps


class Curtain:
    def __init__(self,item,source):
        from .workflow import outlines_world
        self.item=item
        self.origin,self.u,self.v,self.d,self.camera,self.path,self.corners,_=projections.xy_projection(item,outlines_world(item),source)
        self.lengths=[0.]
        for a,b in zip(self.path,self.path[1:]):self.lengths.append(self.lengths[-1]+(b-a).length)
        self.knot_parameters={}

    def screen(self,p):
        if self.item.perspective:
            ray=p-self.camera;denominator=ray.dot(self.d)
            if abs(denominator)<1e-12:raise geo.GeometryError('Модель пересекает плоскость камеры; измените вид')
            p=self.camera+ray*((self.origin-self.camera).dot(self.d)/denominator)
        return Vector(((p-self.origin).dot(self.u),(p-self.origin).dot(self.v)))

    def parameters(self,p):
        q=self.screen(p);candidates=[]
        for i,(a,b) in enumerate(zip(self.path,self.path[1:])):
            delta=b-a;t=max(0.,min(1.,(q-a).dot(delta)/delta.length_squared))
            candidates.append(((a+delta*t-q).length_squared,self.lengths[i]+delta.length*t))
        s=self.knot_parameters.get(tuple(p),min(candidates)[1])
        for knot in self.lengths:
            if abs(s-knot)<self.lengths[-1]*1e-7:s=knot;break
        return Vector((s,(p-self.origin).dot(self.d),0))

    def point(self,s,depth):
        i=max(0,min(len(self.path)-2,bisect_right(self.lengths,s)-1))
        t=max(0.,min(1.,(s-self.lengths[i])/(self.lengths[i+1]-self.lengths[i])))
        q=self.path[i].lerp(self.path[i+1],t)
        p=self.origin+self.u*q.x+self.v*q.y
        if self.item.perspective:
            ray=p-self.camera
            return self.camera+ray*((depth+(self.origin-self.camera).dot(self.d))/ray.dot(self.d))
        return p+self.d*depth

    def patch(self,ring,exact=True):
        """Unroll along stroke length/depth, then fold back on the same curtain."""
        chart=[self.parameters(p) for p in ring]
        positions,faces,count=caps.make_patch(chart)
        bm=bmesh.new()
        try:
            refs=[bm.verts.new(p) for p in positions]
            for face in faces:bm.faces.new([refs[i] for i in face])
            if exact:
                low,high=min(p.x for p in chart),max(p.x for p in chart)
                for knot in self.lengths[1:-1]:
                    if low+1e-7<knot<high-1e-7:
                        bmesh.ops.bisect_plane(bm,geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
                            dist=max(self.lengths[-1]*1e-8,1e-9),plane_co=(knot,0,0),plane_no=(1,0,0))
            bmesh.ops.triangulate(bm,faces=list(bm.faces));bm.verts.index_update()
            positions=[ring[i].copy() if i<count else self.point(v.co.x,v.co.y) for i,v in enumerate(bm.verts)]
            faces=[tuple(v.index for v in f.verts) for f in bm.faces]
            return caps.check_patch((positions,faces,count))
        finally:bm.free()

    def planes(self,i):
        a,b=self.path[i:i+2];t=(self.u*(b.x-a.x)+self.v*(b.y-a.y)).normalized()
        pa=self.origin+self.u*a.x+self.v*a.y;pb=self.origin+self.u*b.x+self.v*b.y
        if self.item.perspective:
            normal=(pa-self.camera).cross(pb-self.camera).normalized()
            height=(self.origin-self.camera).dot(self.d)
            start=t*height-self.d*(pa-self.camera).dot(t)
            end=-t*height+self.d*(pb-self.camera).dot(t)
            return self.camera,normal,((self.camera,start),(self.camera,end))
        return pa,t.cross(self.d).normalized(),((pa,t),(pb,-t))


def clip_segment(p,q,planes,eps,with_limits=False):
    low,high=0.,1.;low_limit=high_limit=None
    for index,(origin,normal) in enumerate(planes):
        a=(p-origin).dot(normal);b=(q-origin).dot(normal)
        tolerance=eps*normal.length
        # A near-boundary endpoint belongs to the clipping plane. Keeping the
        # entire outside segment when its other endpoint is near zero creates
        # crossing constraints in the adjacent curtain panel.
        if abs(a)<=tolerance:a=0.
        if abs(b)<=tolerance:b=0.
        if a<0 and b<0:return None
        if a<0<=b:
            t=-a/(b-a)
            if t>=low:low=t;low_limit=index
        elif b<0<=a:
            t=-a/(b-a)
            if t<=high:high=t;high_limit=index
    if high-low<1e-10:return None
    values=p.lerp(q,low),p.lerp(q,high)
    return (*values,low_limit,high_limit) if with_limits else values


def graph(mesh,item,source):
    """Intersect triangle skin with finite curtain panels, embedding shared cuts."""
    from .linecuts import EmbeddedSkin
    field=Curtain(item,source);bm=bmesh.new();result=None
    try:
        bm.from_mesh(mesh);skin=EmbeddedSkin(bm,geo.extent(mesh));eps=skin.eps
        near,far=projections.depth_vertices(field.path,item,(field.origin,field.u,field.v,field.d,field.camera),field.corners)
        n=len(near);panels=[tri for i in range(n-1) for tri in ((i,i+1,n+i+1),(i,n+i+1,n+i))]
        curtain_tree=BVHTree.FromPolygons(near+far,panels,all_triangles=True,epsilon=eps*4)
        candidates=sorted({(panel//2,face) for panel,face in curtain_tree.overlap(skin.tree)})
        used=set();planes={};knot_nodes={}
        for segment,face in candidates:
            if segment not in planes:planes[segment]=field.planes(segment)
            origin,normal,limits=planes[segment]
            tri=skin.triangles[face];ps=[skin.coords[v] for v in tri];distances=[(p-origin).dot(normal) for p in ps]
            if all(abs(d)<=eps for d in distances):continue
            hits=[]
            for i,a in enumerate(ps):
                j=(i+1)%3;da,db=distances[i],distances[j]
                if abs(da)<=eps:hits.append(a.copy())
                if da*db<0 and abs(da)>eps and abs(db)>eps:hits.append(a.lerp(ps[j],da/(da-db)))
            if len(hits)<2:continue
            p,q=max(((a,b) for a in hits for b in hits),key=lambda pair:(pair[1]-pair[0]).length_squared)
            clipped=clip_segment(p,q,limits,eps,with_limits=True)
            if clipped is None or (clipped[1]-clipped[0]).length<eps:continue
            nodes=[]
            for point,limit in zip(clipped[:2],clipped[2:]):
                # Adjacent panels meet on one camera ray. At grazing angles,
                # separately rounded intersections on the same skin triangle
                # can differ enough to create a false crossing in CDT.
                key=(face,segment+limit) if limit is not None else None
                if key is not None:
                    if key not in knot_nodes:knot_nodes[key]=skin.face_node(point,face)
                    node=knot_nodes[key];nodes.append(node)
                    field.knot_parameters[tuple(skin.coords[node])]=field.lengths[segment+limit]
                else:nodes.append(skin.face_node(point,face))
            a,b=nodes
            if a==b:continue
            skin.constraints[face].add(tuple(sorted((a,b))));used.update((a,b))
        if not used:
            return None,[],[],field
        triangles,styles=skin.triangulate(used)
        result=bmesh.new();needed=sorted({v for tri in triangles for v in tri})
        refs={i:result.verts.new(skin.coords[i]) for i in needed}
        for tri,(material,smooth) in zip(triangles,styles):
            try:f=result.faces.new([refs[i] for i in tri])
            except ValueError as error:
                raise geo.GeometryError('Не удалось перестроить участок сетки на разрезе',
                                        polygons=[[skin.coords[i] for i in tri]]) from error
            f.material_index=material;f.smooth=smooth
        result.verts.index_update();result.edges.index_update();result.faces.index_update()
        result.verts.ensure_lookup_table();result.edges.ensure_lookup_table();result.faces.ensure_lookup_table()
        barriers=set()
        for face,constraints in skin.constraints.items():
            tri=skin.triangles[face]
            available=set(tri)|set(skin.interior_nodes[face])
            for a,b in zip(tri,tri[1:]+tri[:1]):available.update(v for _,v in skin.edge_nodes[tuple(sorted((a,b)))] if v in used)
            for a,b in constraints:
                p,q=skin.coords[a],skin.coords[b];delta=q-p
                nodes=sorted((v for v in available if v in refs and geo.segment_distance(skin.coords[v],p,q)<eps*4),
                             key=lambda v:(skin.coords[v]-p).dot(delta))
                for u,v in zip(nodes,nodes[1:]):
                    edge=result.edges.get((refs[u],refs[v]))
                    if edge:barriers.add(edge)
        adjacent=defaultdict(list)
        for edge in barriers:
            for vertex in edge.verts:adjacent[vertex].append(edge)
        bad=[v for v,edges in adjacent.items() if len(edges)!=2]
        if bad:
            raise geo.GeometryError('Штрих обрывается внутри модели. Продлите его концы до пустого места',
                                    segments=[[v.co for v in e.verts] for v in bad for e in adjacent[v]])
        remaining=set(barriers);routes=[]
        while remaining:
            edge=min(remaining,key=lambda e:e.index);start=edge.verts[0];vertex=start;route=[]
            while True:
                route.append(vertex.index);remaining.discard(edge);vertex=edge.other_vert(vertex)
                if vertex==start:break
                edge=next(e for e in adjacent[vertex] if e!=edge)
            routes.append(route)
        groups=geo.face_groups(result,{e.index for e in barriers})
        if len(groups)<=len(geo.face_groups(result,set())):
            raise geo.GeometryError('Штрих не отделил часть модели. Проведите его через все места соединения')
        result.normal_update();output=result;result=None
        return output,routes,groups,field
    finally:
        bm.free()
        if result is not None:result.free()


def split(mesh,item,source,polygons=False):
    from .planecuts import graph as plane_graph,keep_uncut_islands
    bm,routes,groups,field=(plane_graph(mesh,item,source) if item.kind=='PLANE' else graph(mesh,item,source))
    if not routes:return []
    if polygons:
        loops=[[bm.verts[i].co.copy() for i in route] for route in routes];bm.free()
        bm,routes,groups=geo.surface_graph(mesh,loops,smoothing=[0]*len(loops),modes=['POLYGONS']*len(loops))
    groups=keep_uncut_islands(bm,routes,groups)
    if item.kind=='PLANE' and polygons:
        from .polygoncuts import Field
        patch_factory=Field(item,source).patch
    else:patch_factory=lambda ring:field.patch(ring,exact=not polygons)
    parts,_=geo.surface_split(mesh,[],prepared_graph=(bm,routes,groups),patch_factory=patch_factory)
    return parts


def plane_slab(item,source,gap):
    from .workflow import outlines_world
    vertices,_=projections.curtain(item,outlines_world(item),source)
    normal=(projections.world_matrix(item.helper).to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
    # curtain order is near-start, near-end, far-start, far-end.
    ring=[vertices[i] for i in (0,1,3,2)]
    coords=[p+normal*sign*gap*.5 for sign in (-1,1) for p in ring]
    faces=[(3,2,1,0),(4,5,6,7)]+[(i,(i+1)%4,(i+1)%4+4,i+4) for i in range(4)]
    mesh=bpy.data.meshes.new('Контур · ограниченный зазор')
    mesh.from_pydata(coords,[],faces)
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(mesh)
    finally:bm.free()
    mesh.update();return mesh
