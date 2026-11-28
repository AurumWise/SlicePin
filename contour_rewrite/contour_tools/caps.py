# SPDX-License-Identifier: GPL-3.0-or-later
"""Harmonic contact patches with fixed boundaries and shared build geometry."""
import bpy
from mathutils import Vector,Matrix
from mathutils.geometry import delaunay_2d_cdt
from . import geometry as geo
from .projections import world_matrix


def make_patch(ring,resolution=24,iterations=120):
    count=len(ring);origin=sum(ring,Vector())/count
    normal=sum(((a-origin).cross(b-origin) for a,b in zip(ring,ring[1:]+ring[:1])),Vector()).normalized()
    if normal.length<.5:raise geo.GeometryError('Не удалось определить направление поверхности')
    u=normal.orthogonal().normalized();v=normal.cross(u)
    xy=[Vector(((p-origin).dot(u),(p-origin).dot(v))) for p in ring]
    height=[(p-origin).dot(normal) for p in ring]
    lo=Vector((min(p.x for p in xy),min(p.y for p in xy)))
    hi=Vector((max(p.x for p in xy),max(p.y for p in xy)))
    spacing=max(hi.x-lo.x,hi.y-lo.y)/resolution
    if spacing<1e-10:raise geo.GeometryError('Контур слишком мал')
    def inside(p):
        parity=False
        for a,b in zip(xy,xy[1:]+xy[:1]):
            if (a.y>p.y)!=(b.y>p.y) and p.x<(b.x-a.x)*(p.y-a.y)/(b.y-a.y)+a.x:parity=not parity
        return parity
    coords=list(xy)
    for x in range(1,int((hi.x-lo.x)/spacing)+1):
        for y in range(1,int((hi.y-lo.y)/spacing)+1):
            p=lo+Vector((x*spacing,y*spacing))
            if inside(p) and min(geo.segment_distance(p,a,b) for a,b in zip(xy,xy[1:]+xy[:1]))>spacing*.4:
                coords.append(p)
    values,_,faces,orig,_,_=delaunay_2d_cdt(coords,[],[list(range(count))],1,spacing*1e-8,True)
    mapping={i:j for j,indices in enumerate(orig) for i in indices if i<count}
    if len(mapping)!=count or len(set(mapping.values()))!=count:
        bad={i for i in range(count) if i not in mapping or list(mapping.values()).count(mapping.get(i))>1}
        raise geo.GeometryError('Проекция границы складывается; измените обводку',
                                segments=[(ring[i],ring[(i+1)%count]) for i in range(count) if i in bad or (i+1)%count in bad])
    boundary=[mapping[i] for i in range(count)]
    used={i for face in faces for i in face}
    order=boundary+sorted(used-set(boundary));inverse={idx:i for i,idx in enumerate(order)}
    faces=[tuple(inverse[i] for i in face) for face in faces]
    projected=[values[i] for i in order]
    heights=list(height)
    for p in projected[count:]:
        weights=[1/max((p-q).length_squared,spacing*spacing*.01) for q in xy]
        heights.append(sum(w*h for w,h in zip(weights,height))/sum(weights))
    neighbors=[set() for _ in order]
    for face in faces:
        for a,b in zip(face,face[1:]+face[:1]):neighbors[a].add(b);neighbors[b].add(a)
    weights=[[(j,1/max((projected[i]-projected[j]).length,spacing*.01)) for j in neighbors[i]] for i in range(count,len(order))]
    for _ in range(iterations):
        updated=[sum(heights[j]*w for j,w in row)/sum(w for _,w in row) for row in weights]
        heights[count:]=updated
    positions=[p.copy() for p in ring]+[origin+u*p.x+v*p.y+normal*h for p,h in zip(projected[count:],heights[count:])]
    # CDT may simplify a run of numerically collinear boundary vertices. Restore
    # every original rim edge, so the patch shares the exact skin topology.
    for _ in range(count):
        incidence={}
        for face in faces:
            for a,b in zip(face,face[1:]+face[:1]):
                key=tuple(sorted((a,b)));incidence[key]=incidence.get(key,0)+1
        replacement=None
        for face_index,face in enumerate(faces):
            for a,b in zip(face,face[1:]+face[:1]):
                if a>=count or b>=count or abs(a-b) in {1,count-1} or incidence[tuple(sorted((a,b)))]!=1:continue
                candidates=[]
                for step in (-1,1):
                    chain=[a];current=a
                    while current!=b:
                        current=(current+step)%count;chain.append(current)
                    if all(geo.segment_distance(projected[i],projected[a],projected[b])<spacing*1e-4 for i in chain):candidates.append(chain)
                if candidates:
                    chain=min(candidates,key=len);other=next(i for i in face if i not in {a,b})
                    replacement=(face_index,[(x,y,other) for x,y in zip(chain,chain[1:])]);break
            if replacement:break
        if not replacement:break
        index,triangles=replacement;faces[index:index+1]=triangles
    # Boundary chords can already be edges of the scanned skin. Fresh interior
    # vertices prevent the cap from reusing a skin face or creating four-face edges.
    risky={tuple(sorted((a,b))) for face in faces for a,b in zip(face,face[1:]+face[:1])
           if a<count and b<count and abs(a-b) not in {1,count-1}}
    midpoints={}
    for a,b in risky:
        midpoints[(a,b)]=len(positions);positions.append((positions[a]+positions[b])*.5)
    refined=[]
    for face in faces:
        edges=list(zip(face,face[1:]+face[:1]))
        if any(tuple(sorted(e)) in risky for e in edges) or all(i<count for i in face):
            center=len(positions);positions.append(sum((positions[i] for i in face),Vector())/len(face))
            for a,b in edges:
                mid=midpoints.get(tuple(sorted((a,b))))
                if mid is None:refined.append((a,b,center))
                else:refined.extend(((a,mid,center),(mid,b,center)))
        else:refined.append(face)
    faces=refined
    return check_patch((positions,faces,count))


def check_patch(patch):
    """Report the actual missing or overused seam edges before using the cap."""
    positions,faces,count=patch
    incidence={}
    for face in faces:
        for a,b in zip(face,face[1:]+face[:1]):
            key=tuple(sorted((a,b)));incidence[key]=incidence.get(key,0)+1
    rim={tuple(sorted((i,(i+1)%count))) for i in range(count)}
    broken={e for e in rim if incidence.get(e)!=1}|{e for e,n in incidence.items() if n!=(1 if e in rim else 2)}
    if broken:
        raise geo.GeometryError('Не удалось состыковать гладкую поверхность с краем; немного измените обводку',
                                segments=[(positions[a],positions[b]) for a,b in broken],
                                polygons=[[positions[i] for i in face] for face in faces if any(tuple(sorted(e)) in broken for e in zip(face,face[1:]+face[:1]))],
                                patch=(positions,faces,count))
    return patch


def attach(bm,ring,patch):
    positions,faces,count=patch
    if count!=len(ring):raise geo.GeometryError('Граница поверхности изменилась; обновите предпросмотр')
    refs=list(ring)+[bm.verts.new(p) for p in positions[count:]]
    edge=next((e for e in ring[0].link_edges if e.other_vert(ring[0])==ring[1] and e.link_faces),None)
    if edge is None:
        raise geo.GeometryError('Не найден край для стыковки поверхности',segments=[(ring[0].co,ring[1].co)])
    skin_direction=next(l.vert==ring[0] for l in edge.link_faces[0].loops if l.edge==edge)
    caps=[]
    for face in faces:
        try:caps.append(bm.faces.new([refs[i] for i in face]))
        except ValueError as error:
            polygon=[refs[i].co.copy() for i in face]
            raise geo.GeometryError('Не удалось пристыковать полигон поверхности. Измените ближайшие узлы.',
                                    polygons=[polygon],segments=list(zip(polygon,polygon[1:]+polygon[:1])),patch=patch) from error
    cap=next(f for f in edge.link_faces if f in set(caps))
    direction=next(l.vert==ring[0] for l in cap.loops if l.edge==edge)
    if direction==skin_direction:
        import bmesh
        bmesh.ops.reverse_faces(bm,faces=caps)
    for face in caps:face.smooth=True


def for_graph(mesh,bm,route,groups):
    """Use a flat chart only when its entire patch fits inside the source."""
    ring=[bm.verts[i].co.copy() for i in route]
    try:
        patch=make_patch(ring)
        validate(mesh,patch)
        return patch
    except geo.GeometryError:
        from .volume_caps import from_graph
        patch=from_graph(mesh,bm,route,groups)
        validate(mesh,patch)
        return patch


def read(item,ring):
    obj=item.surface
    if not obj or not obj.get('contour_contact_patch'):return None
    count=obj.get('contour_boundary_count',0)
    if count!=len(ring):return None
    matrix=world_matrix(obj)
    positions=[matrix@v.co for v in obj.data.vertices]
    tolerance=max((p-ring[0]).length for p in ring)*1e-5
    if any((a-b).length>tolerance for a,b in zip(positions[:count],ring)):return None
    return check_patch((positions,[tuple(p.vertices) for p in obj.data.polygons],count))


def retarget(item,ring,base=None):
    """Transfer the deformation field when another contour refines the skin."""
    from mathutils.bvhtree import BVHTree
    from mathutils.geometry import barycentric_transform
    obj=item.surface
    if not obj or not obj.get('contour_deformed'):return None
    rest=obj.get('contour_rest_positions')
    if rest is None or len(rest)!=len(obj.data.vertices)*3:
        raise geo.GeometryError('Не удалось перенести деформацию; обновите поверхность обводки')
    matrix=world_matrix(obj)
    original=[matrix@Vector(rest[i*3:i*3+3]) for i in range(len(obj.data.vertices))]
    changed=[matrix@v.co for v in obj.data.vertices]
    triangles=[tuple(f.vertices) for f in obj.data.polygons]
    tree=BVHTree.FromPolygons(original,triangles,all_triangles=True)
    positions,faces,count=base or make_patch(ring)
    for i in range(count,len(positions)):
        hit,_,face,_=tree.find_nearest(positions[i])
        if face is None:raise geo.GeometryError('Не удалось перенести деформацию поверхности')
        a,b,c=triangles[face]
        positions[i]+=barycentric_transform(hit,original[a],original[b],original[c],changed[a],changed[b],changed[c])-hit
    return positions,faces,count


def prepare(context,item,force=False,keep_deformation=False):
    from .workflow import outlines_world
    from .actions import helpers_collection,tag_helper
    mesh=geo.snapshot(item.source,context.evaluated_depsgraph_get())
    bm=None
    try:
        bm,routes,groups=geo.surface_graph(mesh,[outlines_world(item)],require_split=False,smoothing=[item.surface_smoothing],modes=[item.surface_cut_mode])
        ring=[bm.verts[i].co.copy() for i in routes[0]]
        cached=read(item,ring) if not force else None
        if cached:
            try:validate(mesh,cached)
            except geo.GeometryError:
                if item.surface.get('contour_deformed'):raise
                cached=None
        if cached:
            item.surface_error=''
            from .feedback import clear
            clear(item)
            from .connectors import attach_pin_centers
            attach_pin_centers(context,item)
            item.surface.hide_set(False);return item.surface
        positions,faces,count=for_graph(mesh,bm,routes[0],groups)
    except (ValueError,RuntimeError) as error:
        item.surface_error=str(error)
        if item.surface:item.surface.hide_set(True)
        if item.helper:item.helper.hide_set(False)
        from .feedback import mark
        mark(context,item,error,mesh)
        raise
    finally:
        if bm is not None:bm.free()
        bpy.data.meshes.remove(mesh)
    inverse=world_matrix(item.source).inverted()
    data=bpy.data.meshes.new(item.name+' · гладкая поверхность')
    data.from_pydata([inverse@p for p in positions],[],faces)
    rest=[value for vertex in data.vertices for value in vertex.co]
    if keep_deformation and item.surface:
        from mathutils.kdtree import KDTree
        old=item.surface.data;old_rest=item.surface.get('contour_rest_positions')
        if old_rest is not None and len(old_rest)==len(old.vertices)*3:
            tree=KDTree(len(old.vertices));deltas=[]
            for i,vertex in enumerate(old.vertices):
                point=Vector(old_rest[i*3:i*3+3]);tree.insert(point,i);deltas.append(vertex.co-point)
            tree.balance()
            for vertex in data.vertices[count:]:
                closest=tree.find_n(vertex.co,4)
                weights=[1/max(distance,1e-8)**2 for _,_,distance in closest]
                vertex.co+=sum((deltas[index]*weight for (_,index,_),weight in zip(closest,weights)),Vector())/sum(weights)*.5
    for face in data.polygons:face.use_smooth=True
    if item.surface:
        obj=item.surface;old=obj.data;obj.data=data
        if old.users==0:bpy.data.meshes.remove(old)
    else:
        obj=bpy.data.objects.new(item.name+' · поверхность',data)
        helpers_collection(context,context.scene.contour_settings).objects.link(obj)
        obj.parent=item.source;obj.matrix_parent_inverse=Matrix.Identity(4);obj.matrix_basis=Matrix.Identity(4)
        tag_helper(obj,context.scene.contour_settings);item.surface=obj
    material=bpy.data.materials.get('Контур · поверхность') or bpy.data.materials.new('Контур · поверхность')
    material.diffuse_color=(.13,.58,.72,1);data.materials.append(material)
    obj['contour_contact_patch']=True;obj['contour_boundary_count']=count
    obj['contour_deformed']=False
    obj['contour_rest_positions']=rest
    if keep_deformation:obj['contour_deformed']=True
    obj.display_type='SOLID';obj.show_in_front=True;obj.hide_set(False)
    item.surface_error=''
    from .feedback import clear
    clear(item)
    from .connectors import attach_pin_centers
    attach_pin_centers(context,item)
    return obj


def smooth(mesh,count,iterations=8):
    neighbors=[set() for _ in mesh.vertices]
    for edge in mesh.edges:
        a,b=edge.vertices;neighbors[a].add(b);neighbors[b].add(a)
    boundary=[v.co.copy() for v in mesh.vertices[:count]]
    origin=sum(boundary,Vector())/count
    normal=sum(((a-origin).cross(b-origin) for a,b in zip(boundary,boundary[1:]+boundary[:1])),Vector()).normalized()
    for _ in range(iterations):
        coords=[v.co.copy() for v in mesh.vertices]
        for i in range(count,len(coords)):
            if neighbors[i]:
                average=sum((coords[j] for j in neighbors[i]),Vector())/len(neighbors[i])
                mesh.vertices[i].co=coords[i]+normal*(average-coords[i]).dot(normal)*.45
    mesh.update()


def validate(mesh,patch):
    from .connectors import inside
    positions,faces,count=patch
    tree=geo.mesh_bvh(mesh);epsilon=geo.extent(mesh)*1e-7;cache={}
    def outside(point):
        key=tuple(point)
        if key not in cache:
            nearest=tree.find_nearest(point)
            cache[key]=nearest[3] is not None and nearest[3]>epsilon*8 and not inside(tree,point,epsilon)
        return cache[key]
    for index,point in enumerate(positions[count:],count):
        if outside(point):
            raise geo.GeometryError('Поверхность реза вышла за оболочку: уменьшите деформацию',
                                    polygons=[[positions[i] for i in face] for face in faces if index in face])
    for face in faces:
        points=[positions[i] for i in face]
        probes=[sum(points,Vector())/len(points)]+[(a+b)*.5 for a,b in zip(points,points[1:]+points[:1])]
        if any(outside(p) for p in probes):
            raise geo.GeometryError('Грань стыка пересекает пространство вне модели',polygons=[points])
