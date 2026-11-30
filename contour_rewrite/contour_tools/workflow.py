# SPDX-License-Identifier: GPL-3.0-or-later
"""Transactional adapter: work in a temporary collection, publish on success."""
import uuid

import bpy
from mathutils import Vector
from mathutils.geometry import interpolate_bezier

from . import geometry as geo
from .data import millimeters,effective_cut_mode
from .projections import world_matrix,finite_plane


def boolean_volume_valid(operation,before,tool,after):
    """A small tool cannot erase or create an unrelated large amount of solid."""
    from math import isfinite
    if not all(isfinite(v) and v>=0 for v in (before,tool,after)):return False
    tolerance=max(1e-7,before*1e-5,tool*1e-5)
    if operation=='DIFFERENCE':low,high=max(0.,before-tool),before
    elif operation=='UNION':low,high=max(before,tool),before+tool
    else:low,high=0.,min(before,tool)
    return low-tolerance<=after<=high+tolerance


def local_boolean_valid(original,tool,result,operation,before,after,tool_volume):
    """Confirm a Boolean on a defective scan at points inside the actual tool."""
    if operation not in {'UNION','DIFFERENCE'} or not after['faces']:return False
    tolerance=max(1e-10,before['volume']*1e-8,tool_volume*1e-5)
    if abs(after['volume']-before['volume'])>tool_volume+tolerance:return False
    if abs(after['volume']-before['volume'])<=max(1e-12,before['volume']*1e-10):return False
    from .connectors import inside
    from mathutils import Vector
    epsilon=max(geo.extent(tool)*1e-6,1e-10)
    if operation=='DIFFERENCE':
        return after['volume']<before['volume']*(1-1e-10)
    center=sum((v.co for v in tool.vertices),Vector())/len(tool.vertices)
    probes=[v.co.lerp(center,.15) for v in tool.vertices]
    # Work with bounded samples, independent of source mesh size.
    if len(probes)>96:probes=probes[::max(1,len(probes)//96)][:96]
    old_tree=geo.mesh_bvh(original);new_tree=geo.mesh_bvh(result)
    changes=0
    for p in probes:
        was=inside(old_tree,p,epsilon);now=inside(new_tree,p,epsilon)
        if not now:return False
        changes+=not was
    return bool(changes)


def owner(settings):
    if not settings.owner_id:
        settings.owner_id = uuid.uuid4().hex
    return settings.owner_id


def results(settings):
    key = settings.owner_id
    return [obj for obj in bpy.data.objects if key and obj.get('contour_owner') == key
            and obj.get('contour_role') == 'RESULT']


def outlines_world(item):
    helper = item.helper
    if helper and finite_plane(item):
        matrix=world_matrix(helper)
        return [matrix@Vector(item.points[i].co) for i in (0,len(item.points)-1)]
    if not helper or helper.type != 'CURVE' or len(helper.data.splines) != 1:
        raise geo.GeometryError(f"{item.name}: не найдена кривая; нарисуйте обводку заново")
    spline = helper.data.splines[0]
    closed = item.kind != 'CURVE'
    spline.use_cyclic_u = closed
    if spline.type == 'BEZIER':
        values = []
        points = spline.bezier_points
        for i in range(len(points) if closed else len(points)-1):
            a=points[i]
            b = points[(i+1) % len(points)]
            values.extend(interpolate_bezier(a.co, a.handle_right, b.handle_left, b.co, 9)[:-1])
        if not closed and points:values.append(points[-1].co.copy())
    else:
        values = [Vector(point.co[:3]) for point in spline.points]
    matrix = world_matrix(helper)
    values=[matrix @ point for point in values]
    if item.kind in {'SURFACE','GROOVE'} and item.source:
        from .anchors import project
        values=project(item,values,bpy.context)
    return values


def finite_plane_parts(mesh,item,source,context,gap):
    """Finite zero-width section, optionally subtract a finite gap slab."""
    from .projectedcuts import split,plane_slab
    parts=split(mesh,item,source,polygons=effective_cut_mode(item)=='POLYGONS')
    if not parts or gap<=0 or effective_cut_mode(item)!='LINE':return parts
    tool=None;objects=[];outputs=[]
    try:
        tool=plane_slab(item,source,gap)
        cutter=bpy.data.objects.new('Контур · локальный зазор',tool)
        context.scene.collection.objects.link(cutter);objects.append(cutter)
        for part in parts:
            obj=bpy.data.objects.new('Контур · временная деталь',part)
            context.scene.collection.objects.link(obj);objects.append(obj)
            outputs.append(boolean_result(obj,cutter,context))
        return outputs
    except Exception:
        for output in outputs:
            if not output.users:bpy.data.meshes.remove(output)
        raise
    finally:
        for obj in objects:bpy.data.objects.remove(obj,do_unlink=True)
        for part in parts:
            if not part.users:bpy.data.meshes.remove(part)
        if tool and not tool.users:bpy.data.meshes.remove(tool)


def remove_object(obj):
    data = obj.data
    bpy.data.objects.remove(obj, do_unlink=True)
    if data and data.users == 0:
        if isinstance(data, bpy.types.Mesh):
            bpy.data.meshes.remove(data)
        elif isinstance(data, bpy.types.Curve):
            bpy.data.curves.remove(data)


def boolean_result(obj, cutter, context, operation='DIFFERENCE', strict=True,prepared=None):
    before = prepared['before'] if prepared else geo.mesh_metrics(obj.data)
    original=obj.data
    normalized=prepared['mesh'] if prepared else geo.boolean_ready(original)
    obj.data=normalized
    modifier = obj.modifiers.new("Контур · геометрия", 'BOOLEAN')
    modifier.operation, modifier.object = operation, cutter
    solvers = modifier.bl_rna.properties['solver'].enum_items.keys()
    normalized_metrics=prepared['normalized'] if prepared else geo.mesh_metrics(normalized)
    tool_metrics=geo.mesh_metrics(cutter.data)
    # Coincident skin/contact vertices can belong to a valid closed mesh.
    # Welding them may turn a thin constrained cap into non-manifold edges.
    if normalized_metrics['nonmanifold']>before['nonmanifold']:
        obj.data=original
        normalized_metrics=before
    modifier.solver = 'MANIFOLD' if normalized_metrics['nonmanifold'] == 0 and tool_metrics['nonmanifold']==0 and 'MANIFOLD' in solvers else 'EXACT'
    floating=next((s for s in ('FLOAT','FAST') if s in solvers),None)
    if floating and normalized_metrics['nonmanifold']>max(128,normalized_metrics['faces']*.001):
        modifier.solver=floating
    if hasattr(modifier, 'use_hole_tolerant'):
        modifier.use_hole_tolerant = True
    output = None
    try:
        attempts=[modifier.solver]+(['EXACT'] if modifier.solver!='EXACT' else [])
        if before['nonmanifold']:
            attempts.extend(s for s in ('FLOAT','FAST') if s in solvers and s not in attempts)
        message='Не удалось построить геометрию'
        for solver in attempts:
            modifier.solver=solver
            context.view_layer.update()
            output = bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()),
                                                    preserve_all_data_layers=True,
                                                    depsgraph=context.evaluated_depsgraph_get())
            after = geo.mesh_metrics(output)
            if after['nonmanifold']>before['nonmanifold']:
                geo.clean_boolean_seams(output,original,cutter.data)
                after=geo.mesh_metrics(output)
            invalid_change = strict and (not after['faces'] or
                           (operation=='DIFFERENCE' and after['volume'] >= before['volume']*(1-1e-10)) or
                           (operation=='UNION' and after['volume'] <= before['volume']*(1+1e-10)))
            invalid_topology=after['nonmanifold'] > before['nonmanifold']
            invalid_volume=not boolean_volume_valid(operation,before['volume'],tool_metrics['volume'],after['volume'])
            if (strict and before['nonmanifold'] and operation=='UNION'
                and not invalid_change and not invalid_topology and not invalid_volume):
                invalid_change=not local_boolean_valid(obj.data,cutter.data,output,operation,before,after,tool_metrics['volume'])
            if not invalid_change and not invalid_topology and not invalid_volume:return output
            print('Contour Boolean retry',operation,solver,'input',before,'output',after,flush=True)
            message=('Boolean повредил объём детали; результат не применён' if invalid_volume else
                     'После операции появилась незамкнутая сетка; поправьте инструмент' if invalid_topology else
                     'Инструмент не пересекает деталь или Boolean не дал результата')
            bpy.data.meshes.remove(output);output=None
        raise geo.GeometryError(message)
    except Exception:
        if output:
            bpy.data.meshes.remove(output)
        raise
    finally:
        obj.modifiers.remove(modifier)
        obj.data=original
        if not prepared and normalized.users==0:bpy.data.meshes.remove(normalized)


def boolean_difference(obj,cutter,context):
    return boolean_result(obj,cutter,context)


def build(context, settings):
    from .connectors import sync_scene_units
    from . import progress
    sync_scene_units(context.scene)
    source = settings.source
    from .data import source_poll
    if not source or not source_poll(None,source):
        raise geo.GeometryError("Выберите модель или готовую Mesh-деталь")
    operations = [item for item in settings.outlines if item.enabled]
    if not operations:
        raise geo.GeometryError("Добавьте хотя бы одну обводку или плоскость")
    from .pocketpreview import unit_matches
    for item in operations:
        if item.kind=='GROOVE' and item.surface and item.surface.get('contour_pocket_bottom') and not unit_matches(item,context.scene):
            from .feedback import prepare_item
            prepare_item(context,item)
    if any(item.kind!='SURFACE' and item.surface_error for item in operations):
        raise geo.GeometryError('Есть контуры, требующие правки: отредактируйте их или отключите в списке')
    if any(item.source != source for item in operations):
        raise geo.GeometryError("В списке есть обводки другой модели; отключите их")
    surface = [item for item in operations if item.kind == 'SURFACE']
    retry = [item for item in surface if item.surface_error]
    pins = sum(len([pin for pin in item.pins if pin.enabled]) or
               int(not item.pins and not item.pins_initialized and settings.connector_enabled)
               for item in operations if item.kind != 'GROOVE')
    total = 2 + bool(surface) + len(operations) - len(surface) + len(retry) + 3 * pins
    step = 0

    def stage(label):
        nonlocal step
        start = 98 * step / total
        step += 1
        end = 98 * min(step,total) / total
        progress.report(start,label)
        return progress.span(start,end)

    stage('Подготовка исходной модели')
    token = owner(settings)
    helper_objects=[obj for item in operations for obj in
                    [item.helper,item.surface,item.pocket_marker]+[p.preview for p in item.pins] if obj]
    original_visibility = {obj: obj.hide_get() for obj in [source]+results(settings)+helper_objects}
    original_selected = list(context.selected_objects)
    original_active = context.view_layer.objects.active
    collection = bpy.data.collections.new("Контур · расчёт")
    collection['contour_owner'], collection['contour_role'] = token, 'TEMP'
    context.scene.collection.children.link(collection)
    tracked, objects = [], []

    def adopt(mesh):
        tracked.append(mesh)
        return mesh

    def link(mesh):
        obj = bpy.data.objects.new("Контур · расчёт", mesh)
        collection.objects.link(obj)
        objects.append(obj)
        return obj

    try:
        source.hide_set(False)
        context.view_layer.update()
        from . import connectors,projections
        if retry:
            from .caps import prepare
            for item in retry:
                with stage(item.name + ': повторная проверка стыка'):
                    prepare(context,item)
        for item in operations:
            if item.kind!='GROOVE' and not item.pins and not item.pins_initialized:
                connectors.add_pin(context,settings,item)
        reference = adopt(geo.snapshot(source, context.evaluated_depsgraph_get()))
        meshes = [reference]
        routes = []
        if surface:
            try:
                with stage('Разделение по обводкам'):
                    meshes, routes = geo.surface_split(reference, [outlines_world(item) for item in surface],surface)
            except geo.GeometryError as error:
                index=getattr(error,'outline_index',None)
                if index is None:
                    spots=[p for edge in error.segments for p in edge]+[p for face in error.polygons for p in face]
                    index=min(range(len(surface)),key=lambda i:sum(min((p-q).length_squared for q in outlines_world(surface[i])) for p in spots)) if spots else 0
                item=surface[min(index,len(surface)-1)];item.surface_error=str(error)
                from .feedback import mark
                mark(context,item,error,reference)
                raise
            for mesh in meshes:
                adopt(mesh)
        for operation in (item for item in operations if item.kind == 'PLANE'):
            stage(operation.name + ': разрез плоскостью')
            helper = operation.helper
            if not helper:
                raise geo.GeometryError(f"{operation.name}: плоскость удалена")
            matrix=world_matrix(helper)
            origin = matrix.translation.copy()
            normal = matrix.to_3x3().inverted().transposed() @ Vector((0, 0, 1))
            next_meshes, changed = [], False
            for mesh in meshes:
                if projections.finite_plane(operation):
                    with progress.use(None):
                        parts=finite_plane_parts(mesh,operation,source,context,millimeters(context.scene,settings.gap_mm))
                elif effective_cut_mode(operation)=='POLYGONS':
                    from .polygoncuts import split
                    with progress.use(None):
                        parts=split(mesh,operation,source)
                else:parts = geo.plane_split(mesh, origin, normal, millimeters(context.scene, settings.gap_mm))
                if parts:
                    next_meshes.extend(adopt(part) for part in parts)
                    changed = True
                else:
                    next_meshes.append(mesh)
            if not changed:
                raise geo.GeometryError(f"{operation.name}: плоскость не пересекает детали")
            meshes = next_meshes
        for operation in (item for item in operations if item.kind=='CURVE'):
            stage(operation.name + ': разрез кривой')
            from .projectedcuts import split
            next_meshes=[];changed=False
            for mesh in meshes:
                with progress.use(None):
                    parts=split(mesh,operation,source,polygons=effective_cut_mode(operation)=='POLYGONS')
                if parts:
                    next_meshes.extend(adopt(part) for part in parts);changed=True
                else:next_meshes.append(mesh)
            if not changed:raise geo.GeometryError(operation.name+': штрих не разделил модель')
            meshes=next_meshes
        bodies = [link(mesh) for mesh in meshes]
        inserts = []
        for operation in (item for item in operations if item.kind == 'GROOVE'):
            groove_progress=stage(operation.name + ': построение паза')
            from . import pockets
            with groove_progress, progress.span(0,65):
                insert, volume = pockets.volumes(reference, outlines_world(operation),
                                            millimeters(context.scene, operation.depth_mm),
                                            millimeters(context.scene, operation.clearance_mm),
                                            millimeters(context.scene, operation.bottom_gap_mm),
                                            millimeters(context.scene, operation.floor_mm),
                                            seed=world_matrix(source)@Vector(operation.pocket_seed) if operation.pocket_seed_set else None,
                                            cut_mode=effective_cut_mode(operation))
            adopt(insert); adopt(volume)
            cutter = link(volume)
            cutter.display_type = 'WIRE'
            cutter.hide_render = True
            changed = False
            for body in bodies:
                # Only process parts containing points along the requested path.
                tree = geo.mesh_bvh(body.data)
                near = [tree.find_nearest(p)[3] for p in outlines_world(operation)]
                if not any(distance is not None and distance < geo.extent(reference)*1e-4 for distance in near):
                    continue
                new_mesh = adopt(boolean_difference(body, cutter, context))
                body.data = new_mesh
                changed = True
            if not changed:
                raise geo.GeometryError(f"{operation.name}: паз не найден на текущих деталях")
            inserted=link(insert)
            inserted['contour_is_insert']=True
            inserts.append(inserted)
            bpy.data.objects.remove(cutter, do_unlink=True)
            objects.remove(cutter)
        # Pins are evaluated from their editable preview meshes, so G/R/S and
        # Edit Mode changes are part of the actual union and socket subtraction.
        for operation in (item for item in operations if item.kind!='GROOVE'):
            for pin in operation.pins:
                if not pin.enabled:continue
                if not pin.preview:raise geo.GeometryError(operation.name+': удалён предпросмотр шипа')
                stage(operation.name + ': подготовка шипа')
                pin.preview.hide_set(False)
                connectors.fit_pin(context,operation,pin)
                connectors.attach_pin_centers(context,operation)
                context.view_layer.update()
                if not (operation.surface and (operation.surface.get('contour_contact_patch') or operation.surface.get('contour_polygon_patch')) and pin.attach_to_surface):
                    connectors.align_initial_pin(pin,bodies)
                context.view_layer.update()
                owner_body,socket_body=connectors.adjoining_bodies(pin,bodies,context.scene)
                pin_volume=adopt(geo.snapshot(pin.preview,context.evaluated_depsgraph_get()))
                socket_volume=adopt(connectors.socket_mesh(pin,context.scene,context.evaluated_depsgraph_get()))
                tool=link(pin_volume)
                stage(operation.name + ': соединение шипа с деталью')
                owner_body.data=adopt(boolean_result(owner_body,tool,context,'UNION'))
                tool.data=socket_volume
                stage(operation.name + ': построение ответного отверстия')
                socket_body.data=adopt(boolean_result(socket_body,tool,context,'DIFFERENCE'))
                bpy.data.objects.remove(tool,do_unlink=True);objects.remove(tool)
        progress.report(98,'Сохранение готовых деталей')
        bodies.extend(inserts)
        # Work is complete: the previous successful result is replaced only now.
        previous_collections = [c for c in bpy.data.collections if c != collection
                                and c.get('contour_owner') == token and c.get('contour_role') == 'RESULT']
        for index, obj in enumerate(bodies, 1):
            obj.name = f"{source.name}_{'insert' if obj.get('contour_is_insert') else 'part'}_{index:02d}"
            obj['contour_owned'], obj['contour_owner'], obj['contour_role'] = True, token, 'RESULT'
        for item, route in zip(surface, routes):
            # Display the actual mesh-edge boundary used, rather than the sketch.
            helper = item.helper
            if helper:
                helper['contour_routed_points'] = [value for p in route for value in p]
        source.hide_set(True)
        for item in operations:
            if item.helper:
                item.helper.hide_set(True)
            if item.surface:item.surface.hide_set(True)
            if item.pocket_marker:item.pocket_marker.hide_set(True)
            for pin in item.pins:
                if pin.preview:pin.preview.hide_set(True)
        for obj in context.selected_objects:
            obj.select_set(False)
        for obj in bodies:
            obj.select_set(True)
        context.view_layer.objects.active = bodies[0]
        # The commit starts after all geometry and new-object configuration.
        # Exclude the still-temporary collection from the previous result list.
        from .plans import protected_inputs
        inputs=protected_inputs(settings)
        for old in previous_collections:
            for obj in list(old.objects):
                if obj.get('contour_owner') == token and obj.get('contour_role') == 'RESULT':
                    if obj in inputs:
                        obj['contour_role']='SOURCE';obj.hide_set(True)
                    else:remove_object(obj)
            if not old.objects and not old.children:
                bpy.data.collections.remove(old)
            elif all(o.get('contour_role')=='SOURCE' for o in old.objects) and not old.children:
                old.name,old['contour_role']='SlicePin · исходники','SOURCES'
        collection.name, collection['contour_role'] = "Контур · результат", 'RESULT'
        for index, obj in enumerate(bodies, 1):
            obj.name = f"{source.name}_{'insert' if obj.get('contour_is_insert') else 'part'}_{index:02d}"
        settings.status = f"Создано деталей: {len(bodies)} · исходник сохранён"
        return bodies
    except Exception:
        for obj in list(collection.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.collections.remove(collection)
        for obj, hidden in original_visibility.items():
            if obj and obj.name in bpy.data.objects:
                obj.hide_set(hidden)
        for obj in original_selected:
            if obj and obj.name in bpy.data.objects:
                obj.select_set(True)
        if original_active and original_active.name in bpy.data.objects:
            context.view_layer.objects.active = original_active
        raise
    finally:
        for mesh in tracked:
            if mesh.users == 0 and mesh.name in bpy.data.meshes:
                bpy.data.meshes.remove(mesh)
