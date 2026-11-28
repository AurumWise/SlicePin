# SPDX-License-Identifier: GPL-3.0-or-later
"""Editable pin previews and matching sockets, independent of the cut method."""
from math import pi,cos,sin
import uuid
import bmesh
import bpy
from mathutils import Matrix,Vector
from . import geometry as geo
from .data import millimeters
from .projections import world_matrix,source_corners

FITTING=False


def previous_unit_scale(pin,scene):
    if pin.unit_scale_hint>0:return pin.unit_scale_hint
    try:return float(pin.preview.get('contour_profile_signature','').rsplit('|',1)[-1])
    except (ValueError,AttributeError):return millimeters(scene,1.)


def sync_pin_units(pin,scene):
    """Migrate dimensions, retaining the actual editable pin mesh and transform."""
    if not pin.preview:return False
    current=millimeters(scene,1.);previous=previous_unit_scale(pin,scene)
    if abs(previous-current)<=max(previous,current)*1e-7:
        pin.unit_scale_hint=current;return False
    from . import data
    paused=data.PLAN_LOADING;data.PLAN_LOADING=True
    try:
        pin.unit_scale_hint=current
        pin.width_mm*=previous/current;pin.length_mm*=previous/current
        pin.preview['contour_profile_signature']=f'{pin.shape}|{pin.width_mm:.9g}|{pin.length_mm:.9g}|{current:.9g}'
    finally:data.PLAN_LOADING=paused
    return True


def sync_scene_units(scene):
    settings=getattr(scene,'contour_settings',None)
    if not settings:return
    pins=[p for i in settings.outlines for p in i.pins]
    pins.extend(p for plan in settings.saved_plans for i in plan.outlines for p in i.pins)
    # Several plans can refer to the same preview. Read all old hints before
    # updating any preview signature, so each saved property record migrates.
    for pin in pins:
        if not pin.unit_scale_hint:pin.unit_scale_hint=previous_unit_scale(pin,scene)
    for pin in pins:sync_pin_units(pin,scene)


def attach_pin_centers(context,item):
    """Translate pin origins onto the edited contact, retaining R/S and XY placement."""
    surface=item.surface
    pins=[p for p in item.pins if p.preview and p.attach_to_surface]
    if not surface or not (surface.get('contour_contact_patch') or surface.get('contour_polygon_patch')) or not pins:return
    from mathutils.bvhtree import BVHTree
    surface_matrix=world_matrix(surface)
    vertices=[surface_matrix@v.co for v in surface.data.vertices]
    tree=BVHTree.FromPolygons(vertices,[tuple(p.vertices) for p in surface.data.polygons])
    epsilon=max((p-vertices[0]).length for p in vertices)*1e-6
    for pin in pins:
        obj=pin.preview;matrix=world_matrix(obj);center=matrix.translation.copy()
        nearest=tree.find_nearest(center)
        if nearest[0] is None or nearest[3]<epsilon:continue
        direction=(matrix.to_3x3()@Vector((0,0,1))).normalized()
        hits=[tree.ray_cast(center,direction*sign)[0] for sign in (-1,1)]
        hits=[p for p in hits if p is not None]
        target=min(hits,key=lambda p:(p-center).length) if hits else nearest[0]
        saved=obj.get('contour_initial_transform')
        original=[v for row in obj.matrix_basis for v in row]
        was_initial=saved is not None and max(abs(a-b) for a,b in zip(saved,original))<1e-5
        matrix.translation=target
        obj.matrix_basis=world_matrix(obj.parent).inverted()@matrix if obj.parent else matrix
        if was_initial:obj['contour_initial_transform']=[v for row in obj.matrix_basis for v in row]


def fit_stamp(context,item,preset):
    import hashlib
    from array import array
    source=item.source.evaluated_get(context.evaluated_depsgraph_get())
    mesh=source.data
    coords=array('f',[0.])*(len(mesh.vertices)*3);mesh.vertices.foreach_get('co',coords)
    loops=array('i',[0])*len(mesh.loops);mesh.loops.foreach_get('vertex_index',loops)
    totals=array('i',[0])*len(mesh.polygons);mesh.polygons.foreach_get('loop_total',totals)
    digest=hashlib.sha256(coords.tobytes()+loops.tobytes()+totals.tobytes())
    controls=[]
    from .projections import finite_plane
    if finite_plane(item):controls=[tuple(p.co) for p in (item.points[0],item.points[-1])]
    if item.helper.type=='CURVE':
        for spline in item.helper.data.splines:
            if spline.type=='BEZIER':
                controls.extend(tuple(v for co in (p.co,p.handle_left,p.handle_right) for v in co) for p in spline.bezier_points)
            else:controls.extend(tuple(p.co) for p in spline.points)
    digest.update(repr((controls,tuple(v for row in world_matrix(item.helper) for v in row),
                        tuple(v for row in world_matrix(item.source) for v in row),millimeters(context.scene,1),preset,
                        item.surface_cut_mode if item.is_property_set('surface_cut_mode') else None)).encode())
    return digest.hexdigest()


def fingerprint(mesh,topology=False):
    import hashlib
    from array import array
    coordinates=array('f',[0.])*(len(mesh.vertices)*3)
    mesh.vertices.foreach_get('co',coordinates)
    digest=hashlib.sha256(coordinates.tobytes())
    if topology:
        loops=array('i',[0])*len(mesh.loops);mesh.loops.foreach_get('vertex_index',loops)
        totals=array('i',[0])*len(mesh.polygons);mesh.polygons.foreach_get('loop_total',totals)
        digest.update(loops.tobytes()+totals.tobytes())
    return digest.hexdigest()


def untouched(pin):
    obj=pin.preview
    if not obj:return False
    saved=obj.get('contour_initial_transform')
    current=[v for row in obj.matrix_basis for v in row]
    return (saved is not None and max(abs(a-b) for a,b in zip(saved,current))<1e-5
            and obj.get('contour_initial_mesh')==fingerprint(obj.data))


def fit_pin(context,item,pin,force=False):
    global FITTING
    sync_pin_units(pin,context.scene)
    if not force and (not pin.auto_size or not untouched(pin)):return
    stamp=fit_stamp(context,item,pin.size_preset)
    if not force and pin.preview.get('contour_fit_stamp')==stamp:return
    from .sections import dimensions
    center,normal,tangent,width,length=dimensions(item,item.source,context,pin.size_preset)
    FITTING=True
    try:
        pin.width_mm=width/millimeters(context.scene,1)
        pin.length_mm=length/millimeters(context.scene,1)
    finally:FITTING=False
    if pin.preview:
        pin.preview.matrix_basis=world_matrix(item.helper).inverted()@orientation(center,normal,tangent)
        refresh_pin(pin,context.scene)
        pin.preview['contour_initial_transform']=[v for row in pin.preview.matrix_basis for v in row]
        pin.preview['contour_initial_mesh']=fingerprint(pin.preview.data)
        pin.preview['contour_fit_stamp']=stamp
    pin.auto_size=True
    attach_pin_centers(context,item)


def orientation(center,normal,tangent=None):
    z=Vector(normal).normalized()
    x=Vector(tangent) if tangent is not None else z.orthogonal()
    x=(x-z*x.dot(z)).normalized()
    y=z.cross(x).normalized()
    return Matrix(((x.x,y.x,z.x,center.x),(x.y,y.y,z.y,center.y),
                   (x.z,y.z,z.z,center.z),(0,0,0,1)))


def pin_mesh(shape,width,length,side='A'):
    if shape=='CHAMFER_BOX':
        bm=bmesh.new()
        try:
            rings=[]
            for z,factor in ((-length*.5,1.),(length*.5,.9)):
                half=width*factor*.5
                rings.append([bm.verts.new((x*half,y*half,z)) for x,y in ((-1,-1),(1,-1),(1,1),(-1,1))])
            base,tip=rings
            bm.faces.new(tuple(reversed(base)));bm.faces.new(tip)
            for i in range(4):
                j=(i+1)%4
                bm.faces.new((base[i],base[j],tip[j],tip[i]))
            bm.normal_update()
            bmesh.ops.bevel(bm,geom=list(bm.edges),offset=min(width*.07,length*.08),segments=1,affect='EDGES',clamp_overlap=True)
            if side=='B':
                for vertex in bm.verts:vertex.co.z=-vertex.co.z
            bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
            if bm.calc_volume(signed=True)<0:bmesh.ops.reverse_faces(bm,faces=list(bm.faces))
            mesh=bpy.data.meshes.new('Контур · куб с фасками')
            bm.to_mesh(mesh);mesh.update()
            return mesh
        finally:bm.free()
    segments=4 if shape=='BOX' else 6 if shape=='HEX' else 48
    radius=width/(2*cos(pi/segments)) if shape in {'BOX','HEX'} else width*.5
    angle=pi/4 if shape=='BOX' else 0.
    vertices=[(radius*cos(angle+i*2*pi/segments),radius*sin(angle+i*2*pi/segments),z)
              for z in (-length*.5,length*.5) for i in range(segments)]
    faces=[tuple(reversed(range(segments))),tuple(range(segments,2*segments))]
    faces.extend((i,(i+1)%segments,(i+1)%segments+segments,i+segments) for i in range(segments))
    mesh=bpy.data.meshes.new('Контур · шип')
    mesh.from_pydata(vertices,[],faces)
    mesh.update()
    return mesh


def refresh_pin(pin,scene):
    obj=pin.preview
    if not obj:return
    sync_pin_units(pin,scene)
    signature=f'{pin.shape}|{pin.width_mm:.9g}|{pin.length_mm:.9g}|{millimeters(scene,1):.9g}'
    if obj.get('contour_profile_signature')!=signature:
        old=obj.data
        obj.data=pin_mesh(pin.shape,millimeters(scene,pin.width_mm),millimeters(scene,pin.length_mm),pin.side)
        material=bpy.data.materials.get('Контур · шип')
        if material is None:
            material=bpy.data.materials.new('Контур · шип')
            material.diffuse_color=(.85,.48,.10,1)
        obj.data.materials.append(material)
        obj['contour_profile_signature']=signature
        obj['contour_tip_side']=pin.side
        if old and old.users==0:bpy.data.meshes.remove(old)
    elif pin.shape=='CHAMFER_BOX' and obj.get('contour_tip_side',pin.side)!=pin.side:
        # Flip the taper while retaining the user's edited mesh and G/R/S.
        bm=bmesh.new()
        try:
            bm.from_mesh(obj.data)
            for vertex in bm.verts:vertex.co.z=-vertex.co.z
            bmesh.ops.reverse_faces(bm,faces=list(bm.faces))
            bm.normal_update()
            bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
            if bm.calc_volume(signed=True)<0:bmesh.ops.reverse_faces(bm,faces=list(bm.faces))
            bm.to_mesh(obj.data);obj.data.update()
        finally:bm.free()
        obj['contour_tip_side']=pin.side
    obj.hide_set(not pin.enabled)


def default_frame(item,source,context):
    from .sections import section
    center,normal,tangent,_=section(item,source,context)
    return orientation(center,normal,tangent)


def _add_pin(context,settings,item):
    from .actions import helpers_collection,tag_helper
    pin=item.pins.add()
    item.pins_initialized=True
    pin.uid=uuid.uuid4().hex
    pin.unit_scale_hint=millimeters(context.scene,1.)
    pin.enabled=settings.connector_enabled
    pin.shape,pin.width_mm,pin.length_mm=settings.connector_shape,settings.connector_width_mm,settings.connector_length_mm
    pin.clearance_mm,pin.side=settings.connector_clearance_mm,settings.connector_side
    matrix=default_frame(item,settings.source,context)
    mesh=pin_mesh(pin.shape,millimeters(context.scene,pin.width_mm),millimeters(context.scene,pin.length_mm))
    obj=bpy.data.objects.new(item.name+' · шип',mesh)
    helpers_collection(context,settings).objects.link(obj)
    tag_helper(obj,settings)
    obj['contour_pin_uid']=pin.uid
    obj.parent=item.helper
    obj.matrix_parent_inverse=Matrix.Identity(4)
    obj.matrix_basis=world_matrix(item.helper).inverted() @ matrix
    obj['contour_initial_transform']=[value for row in obj.matrix_basis for value in row]
    obj.show_in_front=True
    obj.color=(1,.65,.12,1)
    pin.preview=obj
    item.active_pin=len(item.pins)-1
    refresh_pin(pin,context.scene)
    pin.size_preset=settings.connector_size_preset
    if settings.connector_auto_size:fit_pin(context,item,pin,force=True)
    obj['contour_initial_mesh']=fingerprint(obj.data)
    return pin


def add_pin(context,settings,item):
    count=len(item.pins);initialized=item.pins_initialized
    try:return _add_pin(context,settings,item)
    except Exception:
        from .workflow import remove_object
        while len(item.pins)>count:
            pin=item.pins[-1]
            if pin.preview:remove_object(pin.preview)
            item.pins.remove(len(item.pins)-1)
        item.pins_initialized=initialized
        raise


def align_initial_pin(pin,bodies):
    """Refine only an untouched automatic preview onto the actual shared cap.

    The hand sketch is replaced by an edge route on the mesh. The resulting
    cap can be slightly different; manually moved/rotated previews are never
    snapped. A new initial transform is recorded after this one-time refinement.
    """
    obj=pin.preview
    if not pin.auto_place or not obj:return
    saved=obj.get('contour_initial_transform')
    current=[value for row in obj.matrix_basis for value in row]
    if saved and max(abs(a-b) for a,b in zip(saved,current))>1e-5:return
    matrix=world_matrix(obj);center=matrix.translation
    direction=(matrix.to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
    trees=[geo.mesh_bvh(body.data) for body in bodies]
    scale=max(geo.extent(body.data) for body in bodies)
    candidates=[]
    for i,tree in enumerate(trees):
        point,normal,_,_=tree.find_nearest(center)
        if point is None:continue
        for j,other in enumerate(trees):
            if j==i:continue
            near,opposite,_,distance=other.find_nearest(point)
            if near is not None and distance<scale*1e-5 and normal.dot(opposite)<-.25:
                n=normal if normal.dot(direction)>=0 else -normal
                candidates.append(((point-center).length,(point+near)*.5,n))
    if candidates:
        _,point,normal=min(candidates,key=lambda value:value[0])
        rotation=orientation(point,normal,matrix.to_3x3()@Vector((1,0,0)))
        # Preserve explicit object scaling along each pin axis.
        scale_values=[(matrix.to_3x3()@Vector(tuple(1 if i==axis else 0 for i in range(3)))).length for axis in range(3)]
        rotation=rotation@Matrix.Diagonal((*scale_values,1))
        obj.matrix_basis=world_matrix(obj.parent).inverted()@rotation if obj.parent else rotation
        obj['contour_initial_transform']=[value for row in obj.matrix_basis for value in row]


def socket_mesh(pin,scene,depsgraph):
    sync_pin_units(pin,scene)
    obj=pin.preview
    mesh=geo.snapshot(obj,depsgraph)
    matrix=world_matrix(obj)
    center=matrix.translation
    x=(matrix.to_3x3()@Vector((1,0,0))).normalized()
    y=(matrix.to_3x3()@Vector((0,1,0))).normalized()
    z=x.cross(y).normalized()
    side=millimeters(scene,pin.clearance_mm)
    end=millimeters(scene,pin.end_clearance_mm)
    for vertex in mesh.vertices:
        delta=vertex.co-center
        a,b,c=delta.dot(x),delta.dot(y),delta.dot(z)
        if pin.shape in {'BOX','CHAMFER_BOX'}:
            vertex.co+=x*(side if a>0 else -side)+y*(side if b>0 else -side)
        else:
            radial=x*a+y*b
            if radial.length>1e-12:
                vertex.co+=radial.normalized()*side/(cos(pi/6) if pin.shape=='HEX' else 1)
        if abs(c)>1e-12:vertex.co+=z*(end if c>0 else -end)
    mesh.update()
    return mesh


def inside(tree,point,epsilon):
    def crossings(direction):
        direction=Vector(direction).normalized();hits=0;origin=point.copy()
        for _ in range(128):
            hit,_,_,distance=tree.ray_cast(origin,direction)
            if hit is None:break
            # Rounded, grazing exits can re-hit a neighbouring triangle.
            if distance>epsilon*.5:hits+=1
            origin=hit+direction*epsilon*8
        return hits
    first=crossings((.719,.431,.545))
    if first%2:return True
    if first==0:return False
    # A ray grazing the shell can count an exit twice. Resolve a conflicting
    # nonzero even count with two independent directions instead of rejecting
    # a valid contact surface. Ordinary inside/missed rays keep the fast path.
    second=crossings((-.357,.821,.445))
    if not second%2:return False
    return bool(crossings((.267,-.534,.802))%2)


def adjoining_bodies(pin,bodies,scene):
    matrix=world_matrix(pin.preview)
    center=matrix.translation
    normal=(matrix.to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
    # Probe well inside both sides rather than on a coincident cap triangle.
    world_length=(matrix.to_3x3()@Vector((0,0,millimeters(scene,pin.length_mm)))).length
    inset=world_length*.3
    probes=[center-normal*inset,center+normal*inset]
    found=[]
    for point in probes:
        matches=[]
        for obj in bodies:
            tree=geo.mesh_bvh(obj.data)
            if inside(tree,point,max(geo.extent(obj.data)*1e-7,1e-8)):
                matches.append(obj)
        if len(matches)!=1:
            raise geo.GeometryError('Шип не соединяет две детали. Переместите его на разрез или измените длину')
        found.append(matches[0])
    if found[0]==found[1]:
        raise geo.GeometryError('Шип находится внутри одной детали. Переместите центр на будущий разрез')
    return tuple(found if pin.side=='A' else reversed(found))
