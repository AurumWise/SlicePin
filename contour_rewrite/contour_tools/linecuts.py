# SPDX-License-Identifier: GPL-3.0-or-later
"""Embed drawn surface segments into triangles instead of routing on their edges.

Each stroke segment traces the skin in the plane through its endpoints and
the average local normal. Only crossed triangles are retriangulated. Shared
edge intersections have shared indices, so both sides use the same boundary.
"""
from collections import defaultdict, deque
from heapq import heappop, heappush
import bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import delaunay_2d_cdt
from . import geometry as geo


class EmbeddedSkin:
    def __init__(self,bm,scale):
        from .meshprep import triangulate_skin
        self.preparation=triangulate_skin(bm)
        self.scale=scale;self.source_defects=sum(not e.is_manifold for e in bm.edges)
        bm.verts.ensure_lookup_table();bm.verts.index_update()
        self.coords=[v.co.copy() for v in bm.verts]
        self.triangles=[tuple(v.index for v in f.verts) for f in bm.faces]
        self.styles=[(f.material_index,f.smooth) for f in bm.faces]
        self.normals=[(self.coords[b]-self.coords[a]).cross(self.coords[c]-self.coords[a]).normalized()
                      for a,b,c in self.triangles]
        self.tree=BVHTree.FromPolygons(self.coords,self.triangles,all_triangles=True)
        self.eps=scale*1e-7
        self.edge_faces=defaultdict(set);self.vertex_faces=defaultdict(set)
        for i,tri in enumerate(self.triangles):
            for a,b in zip(tri,tri[1:]+tri[:1]):self.edge_faces[tuple(sorted((a,b)))].add(i)
            for v in tri:self.vertex_faces[v].add(i)
        self.original_count=len(self.coords)
        self.edge_nodes=defaultdict(list);self.interior_nodes=defaultdict(list)
        self.support={};self.constraints=defaultdict(set)

    @classmethod
    def from_mesh(cls,mesh,scale):
        bm=bmesh.new()
        try:
            bm.from_mesh(mesh)
            return cls(bm,scale)
        finally:bm.free()

    def fresh(self):
        """Reuse immutable source topology, never intersections of an old stroke."""
        skin=object.__new__(type(self));skin.__dict__=self.__dict__.copy()
        skin.coords=list(self.coords[:self.original_count])
        skin.edge_nodes=defaultdict(list);skin.interior_nodes=defaultdict(list)
        skin.support={};skin.constraints=defaultdict(set)
        return skin

    def edge_node(self,a,b,t):
        if a>b:a,b,t=b,a,1-t
        length=(self.coords[b]-self.coords[a]).length
        if t*length<=self.eps*4:return a
        if (1-t)*length<=self.eps*4:return b
        edge=(a,b)
        for old,node in self.edge_nodes[edge]:
            if abs(t-old)*length<=self.eps*4:return node
        node=len(self.coords);self.coords.append(self.coords[a].lerp(self.coords[b],t))
        self.edge_nodes[edge].append((t,node));self.support[node]=edge
        return node

    def face_node(self,p,face):
        tri=self.triangles[face]
        for v in tri:
            if (p-self.coords[v]).length<=self.eps*4:return v
        for a,b in zip(tri,tri[1:]+tri[:1]):
            if geo.segment_distance(p,self.coords[a],self.coords[b])<=self.eps*4:
                delta=self.coords[b]-self.coords[a]
                return self.edge_node(a,b,(p-self.coords[a]).dot(delta)/delta.length_squared)
        for node in self.interior_nodes[face]:
            if (p-self.coords[node]).length<=self.eps*4:return node
        node=len(self.coords);self.coords.append(p.copy());self.interior_nodes[face].append(node)
        return node

    def incident_faces(self,node):
        if node<self.original_count:return self.vertex_faces[node]
        return self.edge_faces.get(self.support.get(node),())

    def trace(self,p,q,pface,qface):
        start=self.face_node(p,pface);end=self.face_node(q,qface)
        if start==end:return [start],[]
        if pface==qface:return [start,end],[(pface,start,end)]
        direction=q-p
        normal=direction.cross(self.normals[pface]+self.normals[qface]).normalized()
        if normal.length<.5:normal=direction.cross(self.normals[pface]).normalized()
        if normal.length<.5:
            raise geo.GeometryError('Поставьте промежуточную точку на изгибе оболочки',segments=[(p,q)],
                                    polygons=[[self.coords[n] for n in self.triangles[f]] for f in {pface,qface}])
        queue=deque([pface]);seen=set();graph=defaultdict(list)
        while queue:
            face=queue.popleft()
            if face in seen:continue
            seen.add(face);tri=self.triangles[face]
            distances=[(self.coords[v]-p).dot(normal) for v in tri]
            nodes=set()
            for i,a in enumerate(tri):
                b=tri[(i+1)%3];da,db=distances[i],distances[(i+1)%3]
                if abs(da)<=self.eps:nodes.add(a)
                if da*db<0 and abs(da)>self.eps and abs(db)>self.eps:
                    nodes.add(self.edge_node(a,b,da/(da-db)))
            for node in list(nodes):queue.extend(self.incident_faces(node)-seen)
            if face==pface:nodes.add(start)
            if face==qface:nodes.add(end)
            if len(nodes)<2:continue
            if all(abs(d)<=self.eps for d in distances):
                pairs=[(a,b) for a in nodes for b in nodes if a<b]
            else:
                axis=max((self.coords[a]-self.coords[b] for a in nodes for b in nodes),key=lambda d:d.length_squared).normalized()
                ordered=sorted(nodes,key=lambda n:self.coords[n].dot(axis))
                pairs=list(zip(ordered,ordered[1:]))
            for a,b in pairs:
                midpoint=(self.coords[a]+self.coords[b])*.5
                cost=(self.coords[a]-self.coords[b]).length*(1+4*geo.segment_distance(midpoint,p,q)/direction.length)
                graph[a].append((b,cost,face));graph[b].append((a,cost,face))
        distances={start:0};previous={};heap=[(0,start)]
        while heap:
            cost,node=heappop(heap)
            if cost!=distances[node]:continue
            if node==end:break
            for other,weight,face in graph[node]:
                new=cost+weight
                if new<distances.get(other,float('inf')):
                    distances[other]=new;previous[other]=(node,face);heappush(heap,(new,other))
        if end not in distances:
            raise geo.GeometryError('Линия не проходит по оболочке; добавьте точку между дальними узлами',segments=[(p,q)],
                                    polygons=[[self.coords[n] for n in self.triangles[f]] for f in {pface,qface}])
        path=[end];segments=[]
        while path[-1]!=start:
            node=path[-1];prev,face=previous[node];segments.append((face,prev,node));path.append(prev)
        return list(reversed(path)),list(reversed(segments))

    def add_loop(self,points):
        hits=[self.tree.find_nearest(p) for p in points]
        route=[]
        for a,b in zip(hits,hits[1:]+hits[:1]):
            path,segments=self.trace(a[0],b[0],a[2],b[2])
            route.extend(path[:-1])
            for face,u,v in segments:self.constraints[face].add(tuple(sorted((u,v))))
        if len(route)<3 or len(set(route))!=len(route):
            counts={n:route.count(n) for n in route};bad={n for n,c in counts.items() if c>1}
            raise geo.GeometryError('Контур пересекает или касается себя; поправьте узлы',
                                    segments=[(self.coords[a],self.coords[b]) for a,b in zip(route,route[1:]+route[:1]) if a in bad or b in bad])
        return route

    def triangulate(self,used):
        from .volume_caps import check_cancel
        output=[];styles=[]
        for face,tri in enumerate(self.triangles):
            if not face%4096:check_cancel()
            boundary=[]
            for a,b in zip(tri,tri[1:]+tri[:1]):
                edge=tuple(sorted((a,b)))
                cuts=sorted(((t if a<b else 1-t,node) for t,node in self.edge_nodes[edge] if node in used))
                boundary.extend([a]+[node for _,node in cuts])
            cuts=self.constraints.get(face,set())
            if not cuts and len(boundary)==3:
                output.append(tri);styles.append(self.styles[face]);continue
            ids=list(dict.fromkeys(boundary+[n for pair in sorted(cuts) for n in pair]))
            origin=self.coords[tri[0]];u=(self.coords[tri[1]]-origin).normalized();normal=self.normals[face];v=normal.cross(u)
            coords=[Vector(((self.coords[n]-origin).dot(u),(self.coords[n]-origin).dot(v))) for n in ids]
            inverse={n:i for i,n in enumerate(ids)}
            edges={tuple(sorted((inverse[a],inverse[b]))) for a,b in zip(boundary,boundary[1:]+boundary[:1])}
            edges.update(tuple(sorted((inverse[a],inverse[b]))) for a,b in cuts)
            values,_,faces,orig,_,_=delaunay_2d_cdt(coords,sorted(edges),[],0,self.eps*2,True)
            if any(not indices for indices in orig):
                raise geo.GeometryError('Пересечение внутри полигона. Раздвиньте узлы.',polygons=[[self.coords[n] for n in tri]])
            mapping=[ids[indices[0]] for indices in orig]
            faces=[tuple(mapping[i] for i in f) for f in faces]
            present={n for f in faces for n in f}
            for n in ids:
                if n in present:continue
                replacement=[]
                for f in faces:
                    split=next(((a,b) for a,b in zip(f,f[1:]+f[:1]) if geo.segment_distance(self.coords[n],self.coords[a],self.coords[b])<self.eps),None)
                    if split:
                        a,b=split;c=next(i for i in f if i not in split);replacement.extend(((a,n,c),(n,b,c)))
                    else:replacement.append(f)
                faces=replacement
            for f in faces:
                # Edge intersections are stored in float mesh coordinates.
                # Rounding can make a point on a shared edge look slightly
                # off that edge in each adjacent face's CDT chart. Such a
                # triangle has zero area in the source topology; both charts
                # may emit it, creating a duplicate face and a false seam.
                if any(all(n in (u,w) or self.support.get(n)==tuple(sorted((u,w))) for n in f)
                       for u,w in zip(tri,tri[1:]+tri[:1])):
                    continue
                a,b,c=(self.coords[i] for i in f)
                if (b-a).cross(c-a).length<=self.eps*max((b-a).length,(c-a).length,(c-b).length):continue
                output.append(f if (b-a).cross(c-a).dot(normal)>0 else tuple(reversed(f)))
                styles.append(self.styles[face])
        return output,styles


def surface_graph(mesh,loops,require_split,smoothing,modes,prepared_skin=None):
    from . import progress
    polygon_indices=[i for i,mode in enumerate(modes) if mode!='LINE']
    bm=None;result=None
    try:
        if polygon_indices:
            bm,old_routes,_=geo._polygon_graph(mesh,[loops[i] for i in polygon_indices],False,
                                               [smoothing[i] for i in polygon_indices] if smoothing else None)
            bm.verts.ensure_lookup_table()
            old_refs=[[bm.verts[i] for i in route] for route in old_routes]
        elif prepared_skin is None:
            bm=bmesh.new();bm.from_mesh(mesh);old_routes=[];old_refs=[]
        else:old_routes=[];old_refs=[]
        scale=prepared_skin.scale if prepared_skin is not None and not polygon_indices else geo.extent(mesh)
        skin=prepared_skin.fresh() if prepared_skin is not None and not polygon_indices else EmbeddedSkin(bm,scale)
        progress.report(30,'Трассировка контура')
        if any(not v.is_valid for route in old_refs for v in route):
            raise geo.GeometryError('Граница проходит по повторяющемуся участку оболочки; уточните контур')
        old_routes=[[v.index for v in route] for route in old_refs]
        routes=dict(zip(polygon_indices,old_routes));used={n for r in old_routes for n in r}
        locked_edges={tuple(sorted((a,b))) for r in old_routes for a,b in zip(r,r[1:]+r[:1])}
        for i,points in enumerate(loops):
            if modes[i]!='LINE':continue
            try:
                points=geo.clean_loop(points,scale*1e-8);geo.validate_simple_loop(points,scale*1e-7)
                route=skin.add_loop(points)
            except geo.GeometryError as error:
                error.outline_index=i;raise
            if used.intersection(route) or any(skin.support.get(n) in locked_edges for n in route):
                bad=used.intersection(route)|{n for n in route if skin.support.get(n) in locked_edges}
                raise geo.GeometryError('Обводки касаются друг друга; раздвиньте границы',
                                        segments=[(skin.coords[a],skin.coords[b]) for a,b in zip(route,route[1:]+route[:1]) if a in bad or b in bad])
            routes[i]=route;used.update(route)
        progress.report(55,'Встраивание контура в сетку')
        triangles,styles=skin.triangulate(used)
        result=bmesh.new()
        needed=sorted({n for tri in triangles for n in tri});refs={n:result.verts.new(skin.coords[n]) for n in needed}
        for tri,(material,smooth) in zip(triangles,styles):
            f=result.faces.new([refs[n] for n in tri]);f.material_index=material;f.smooth=smooth
        result.verts.index_update();result.edges.index_update();result.faces.index_update()
        result.verts.ensure_lookup_table();result.edges.ensure_lookup_table();result.faces.ensure_lookup_table()
        if sum(not e.is_manifold for e in result.edges)>skin.source_defects:
            broken=[e for e in result.edges if not e.is_manifold]
            raise geo.GeometryError('Не удалось состыковать границу по линии; немного измените узлы',
                                    segments=[[v.co for v in e.verts] for e in broken],
                                    polygons=[[v.co for v in f.verts] for e in broken for f in e.link_faces])
        routes=[[refs[n].index for n in routes[i]] for i in range(len(loops))]
        barriers=set()
        for route in routes:
            for a,b in zip(route,route[1:]+route[:1]):
                edge=result.edges.get((result.verts[a],result.verts[b]))
                if edge is None:
                    raise geo.GeometryError('Не удалось соединить границу по линии; немного измените узлы',
                                            segments=[(result.verts[a].co,result.verts[b].co)])
                barriers.add(edge.index)
        progress.report(82,'Поиск отдельных частей')
        groups=geo.face_groups(result,barriers)
        if require_split and len(groups)<=len(geo.face_groups(result,set())):
            raise geo.connected_outline_error(result,routes,barriers)
        result.normal_update();output=result;result=None
        return output,routes,groups
    finally:
        if bm is not None:bm.free()
        if result is not None:result.free()
