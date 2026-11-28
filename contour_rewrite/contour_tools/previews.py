# SPDX-License-Identifier: GPL-3.0-or-later
"""Open stroke helpers and periodic refresh of edited curved curtains."""
import uuid
import bpy
from bpy.app.handlers import persistent
from mathutils import Matrix,Vector
from . import geometry as geo,projections

_busy=False


def create_projected(context,settings,points,direction,right,up,camera,perspective=False):
    from .actions import helpers_collection,tag_helper
    from .connectors import add_pin
    if len(points)<2 or (points[-1]-points[0]).length<1e-7:
        raise geo.GeometryError('Проведите линию через модель')
    item=settings.outlines.add()
    item.uid,item.kind,item.source=uuid.uuid4().hex,settings.mode,settings.source
    from .data import new_cut_mode
    item.surface_cut_mode=new_cut_mode(settings)
    item.name=('Плоскость' if item.kind=='PLANE' else 'Кривая')+f' {len(settings.outlines):02d}'
    created=[]
    try:
        if item.kind=='PLANE':
            center=(points[0]+points[-1])*.5
            x=(points[-1]-points[0]).normalized()
            y=Vector(direction).normalized()
            # Perspective rays through the screen line share a plane through
            # the eye, rather than a parallel extrusion approximation.
            if perspective:
                z=(points[0]-camera).cross(points[-1]-camera).normalized()
                y=z.cross(x).normalized()
            else:z=x.cross(y).normalized()
            source_center=sum(projections.source_corners(settings.source),Vector())/8
            center=source_center-z*(source_center-center).dot(z)
            matrix=Matrix(((x.x,y.x,z.x,center.x),(x.y,y.y,z.y,center.y),
                           (x.z,y.z,z.z,center.z),(0,0,0,1)))
            span=max((a-b).length for a in projections.source_corners(settings.source)
                     for b in projections.source_corners(settings.source))*1.2
            mesh=bpy.data.meshes.new(item.name)
            mesh.from_pydata([(-span,-span,0),(span,-span,0),(span,span,0),(-span,span,0)],[],[(0,1,2,3)])
            helper=bpy.data.objects.new(item.name,mesh)
            helper.parent=settings.source
            helper.matrix_parent_inverse=Matrix.Identity(4)
            helper.matrix_basis=settings.source.matrix_world.inverted()@matrix
            helper.display_type='WIRE'
        else:
            data=bpy.data.curves.new(item.name,'CURVE')
            data.dimensions,data.resolution_u='3D',8
            spline=data.splines.new('BEZIER')
            # Preserve the hand stroke within its geometric tolerance; taking
            # every Nth sample loses short bends, while auto handles invent them.
            from .data import millimeters
            controls=projections.simplify_stroke(points,millimeters(context.scene,item.curve_tolerance_mm))
            spline.bezier_points.add(len(controls)-1)
            inverse=settings.source.matrix_world.inverted()
            for control,p in zip(spline.bezier_points,controls):
                control.co=inverse@p
                control.handle_left_type=control.handle_right_type='VECTOR'
            spline.use_cyclic_u=False
            helper=bpy.data.objects.new(item.name,data)
            helper.parent=settings.source
            helper.matrix_parent_inverse=Matrix.Identity(4)
            helper.matrix_basis=Matrix.Identity(4)
        helpers_collection(context,settings).objects.link(helper)
        created.append(helper)
        tag_helper(helper,settings)
        item.helper=helper
        inverse=projections.world_matrix(helper).inverted()
        item.view_direction=inverse.to_3x3()@direction
        item.view_right=inverse.to_3x3()@right
        item.view_up=inverse.to_3x3()@up
        item.camera_origin=inverse@camera
        item.perspective=perspective
        for p in points:item.points.add().co=inverse@p
        if item.kind=='PLANE':
            vertices,_=projections.curtain(item,[points[0],points[-1]],settings.source)
            for vertex,point in zip(helper.data.vertices,[vertices[i] for i in (0,1,3,2)]):vertex.co=inverse@point
            helper.data.update()
        settings.active=len(settings.outlines)-1
        context.view_layer.update()
        refresh_item(context,item)
        add_pin(context,settings,item)
        settings.status=item.name+': проекция сквозь модель; настройте шип'
        return item
    except Exception:
        from .workflow import remove_object
        for pin in item.pins:
            if pin.preview:remove_object(pin.preview)
        if item.surface:remove_object(item.surface)
        for obj in created:
            if obj.name in bpy.data.objects:remove_object(obj)
        settings.outlines.remove(len(settings.outlines)-1)
        raise


def refresh_item(context,item):
    if item.kind not in {'PLANE','CURVE'} or not item.helper or item.helper.mode!='OBJECT':return
    from .workflow import outlines_world,remove_object
    from .actions import helpers_collection,tag_helper
    from .data import effective_cut_mode
    # An open curve always previews its finite curtain, without intersecting
    # the source skin in the UI timer or while finishing a mouse stroke.
    finite=projections.finite_plane(item)
    polygon=effective_cut_mode(item)=='POLYGONS' and item.kind=='PLANE' and not finite
    if item.kind=='PLANE' and not polygon and not finite:
        if item.surface:remove_object(item.surface);item.surface=None
        item.surface_error='';return
    points=outlines_world(item) if item.kind=='CURVE' or finite else []
    from .connectors import fingerprint
    signature=hash((tuple(tuple(p) for p in points),tuple(v for row in projections.world_matrix(item.helper) for v in row),
                    tuple(v for row in item.source.matrix_world for v in row),item.curve_tolerance_mm,polygon,
                    fingerprint(item.source.evaluated_get(context.evaluated_depsgraph_get()).data,topology=True) if polygon else None))
    if item.surface and item.surface.get('contour_curve_signature')==str(signature):
        item.surface_error='';return
    if polygon:
        from .polygoncuts import preview
        source_mesh=geo.snapshot(item.source,context.evaluated_depsgraph_get())
        try:vertices,faces=preview(source_mesh,item,item.source)
        finally:bpy.data.meshes.remove(source_mesh)
    else:vertices,faces=projections.curtain(item,points,item.source)
    if finite and len(item.helper.data.vertices)==4:
        inverse=projections.world_matrix(item.helper).inverted()
        for vertex,point in zip(item.helper.data.vertices,[vertices[i] for i in (0,1,3,2)]):vertex.co=inverse@point
        item.helper.data.update()
    mesh=bpy.data.meshes.new(item.name+' · поверхность')
    mesh.from_pydata(vertices,[],faces)
    if item.surface:
        obj=item.surface;old=obj.data;obj.data=mesh
        if old.users==0:bpy.data.meshes.remove(old)
    else:
        obj=bpy.data.objects.new(item.name+' · поверхность',mesh)
        helpers_collection(context,context.scene.contour_settings).objects.link(obj)
        tag_helper(obj,context.scene.contour_settings)
        obj.display_type='WIRE'
        item.surface=obj
    obj['contour_curve_signature']=str(signature)
    obj['contour_polygon_patch']=polygon
    obj.display_type='SOLID' if polygon else 'WIRE'
    if polygon:
        material=bpy.data.materials.get('Контур · поверхность') or bpy.data.materials.new('Контур · поверхность')
        material.diffuse_color=(.13,.58,.72,1);mesh.materials.append(material)
        for face in mesh.polygons:face.use_smooth=True
    mesh.update()
    item.surface_error=''
    from .connectors import attach_pin_centers
    attach_pin_centers(context,item)


def tick():
    global _busy
    if _busy:return .4
    from .actions import SESSIONS
    if SESSIONS:return .4
    _busy=True
    try:
        from . import anchors
        anchors.tick(bpy.context)
        for scene in bpy.data.scenes:
            settings=getattr(scene,'contour_settings',None)
            if not settings:continue
            from .connectors import sync_scene_units
            sync_scene_units(scene)
            for item in settings.outlines:
                if item.surface and not item.surface.hide_get():
                    from .connectors import fingerprint,attach_pin_centers
                    stamp=str((fingerprint(item.surface.data),tuple(v for row in projections.world_matrix(item.surface) for v in row)))
                    if item.surface.get('contour_attachment_stamp')!=stamp:
                        attach_pin_centers(bpy.context,item);item.surface['contour_attachment_stamp']=stamp
                if item.kind in {'PLANE','CURVE'} and item.source:
                    try:
                        invalid=item.surface and item.surface.get('contour_preview_invalid',False)
                        refresh_item(bpy.context,item)
                        if invalid and item.surface:
                            item.surface['contour_preview_invalid']=False
                            item.surface.hide_set(False)
                            settings.status=item.name+': предпросмотр обновлён'
                    except (ValueError,ReferenceError,RuntimeError) as error:
                        item.surface_error=str(error)
                        if item.surface:
                            item.surface['contour_preview_invalid']=True
                            item.surface.hide_set(True)
                        settings.status=item.name+': '+str(error)
    finally:_busy=False
    return .4


@persistent
def sync_units_on_load(_dummy):
    from .connectors import sync_scene_units
    for scene in bpy.data.scenes:sync_scene_units(scene)


def initial_unit_sync():
    sync_units_on_load(None)
    return None


def register():
    if sync_units_on_load not in bpy.app.handlers.load_post:bpy.app.handlers.load_post.append(sync_units_on_load)
    if not bpy.app.timers.is_registered(initial_unit_sync):bpy.app.timers.register(initial_unit_sync,first_interval=0.)
    if not bpy.app.background and not bpy.app.timers.is_registered(tick):
        bpy.app.timers.register(tick,first_interval=.4,persistent=True)


def unregister():
    if bpy.app.timers.is_registered(initial_unit_sync):bpy.app.timers.unregister(initial_unit_sync)
    if sync_units_on_load in bpy.app.handlers.load_post:bpy.app.handlers.load_post.remove(sync_units_on_load)
    if bpy.app.timers.is_registered(tick):bpy.app.timers.unregister(tick)
