# SPDX-License-Identifier: GPL-3.0-or-later
"""Blender operators and a viewport capture session with explicit cleanup."""
import os
import uuid

import bpy
import gpu
from bpy.props import StringProperty,EnumProperty
from bpy.types import Operator
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Matrix, Vector

from . import geometry as geo, workflow
from .data import active_outline,export_scale,source_poll

SESSIONS = set()


class CT_OT_tool(Operator):
    bl_idname, bl_label = "contour.choose_tool", "Выбрать инструмент"
    tool: StringProperty()

    def execute(self, context):
        settings = context.scene.contour_settings
        settings.surface_cut_mode=settings.cut_mode
        settings.mode=self.tool if self.tool in {'PLANE','CURVE','GROOVE'} else 'SURFACE'
        matches=[i for i,item in enumerate(settings.outlines) if item.kind==settings.mode]
        settings.active=matches[-1] if matches else -1
        if matches:
            from .data import effective_cut_mode
            settings.surface_cut_mode=effective_cut_mode(settings.outlines[settings.active])
        if settings.mode=='SURFACE':settings.input_method='POLYLINE'
        return {'FINISHED'}


class CT_OT_visibility(Operator):
    bl_idname, bl_label, bl_options = "contour.toggle_outline", "Видимость обводки", {'UNDO'}
    uid: StringProperty()

    def execute(self, context):
        for item in context.scene.contour_settings.outlines:
            if item.uid == self.uid and item.helper:
                hidden=not item.helper.hide_get()
                for obj in [item.helper,item.surface,item.pocket_marker,item.diagnostic]:
                    if obj:obj.hide_set(hidden)
                for pin in item.pins:
                    if pin.preview:
                        pin.preview.hide_set(hidden or item.kind=='GROOVE' or not pin.enabled)
        return {'FINISHED'}


def helpers_collection(context, settings):
    token = workflow.owner(settings)
    for collection in bpy.data.collections:
        if collection.get('contour_owner') == token and collection.get('contour_role') == 'HELPERS':
            return collection
    collection = bpy.data.collections.new("Контур · обводки")
    collection['contour_owner'], collection['contour_role'] = token, 'HELPERS'
    context.scene.collection.children.link(collection)
    return collection


def tag_helper(helper, settings):
    helper['contour_owned'], helper['contour_owner'], helper['contour_role'] = True, workflow.owner(settings), 'HELPER'
    helper.hide_render, helper.show_in_front = True, True
    helper.color = (1., .35, .04, 1.)


def add_outline(context, settings, points, method='FREEHAND'):
    source = settings.source
    scale = max(source.dimensions.length, 1e-5)
    points = geo.clean_loop(points, scale*1e-6)
    item = settings.outlines.add()
    helper = curve_data = None
    try:
        item.uid, item.kind, item.source = uuid.uuid4().hex, settings.mode, source
        item.name = ("Паз" if item.kind == 'GROOVE' else "Обводка")+f" {len(settings.outlines):02d}"
        item.surface_cut_mode=settings.surface_cut_mode
        item.width_mm, item.depth_mm, item.floor_mm = settings.width_mm, settings.depth_mm, settings.floor_mm
        item.clearance_mm, item.bottom_gap_mm = settings.clearance_mm, settings.bottom_gap_mm
        inverse = source.matrix_world.inverted()
        local = [inverse @ point for point in points]
        for point in local:
            item.points.add().co = point
        curve_data = bpy.data.curves.new(item.name, 'CURVE')
        curve_data.dimensions, curve_data.resolution_u = '3D', 8
        spline = curve_data.splines.new('BEZIER' if method == 'POLYLINE' else 'POLY')
        if method == 'POLYLINE':
            spline.bezier_points.add(len(local)-1)
            for control, point in zip(spline.bezier_points, local):
                control.co = point
                control.handle_left_type = control.handle_right_type = 'AUTO'
        else:
            spline.points.add(len(local)-1)
            for control, point in zip(spline.points, local):
                control.co = (*point, 1.)
        spline.use_cyclic_u = True
        helper = bpy.data.objects.new(item.name, curve_data)
        helpers_collection(context, settings).objects.link(helper)
        helper.parent = source
        helper.matrix_parent_inverse = Matrix.Identity(4)
        helper.matrix_basis = Matrix.Identity(4)
        tag_helper(helper, settings)
        item.helper = helper
        from . import anchors
        anchors.bind(item,context)
        settings.active = len(settings.outlines)-1
        context.view_layer.update()
        if item.kind=='SURFACE':
            from .connectors import add_pin
            try:add_pin(context,settings,item)
            except (ValueError,RuntimeError) as error:
                for pin in item.pins:
                    if pin.preview:workflow.remove_object(pin.preview)
                item.pins.clear();item.pins_initialized=False
                item.surface_error=str(error)
        settings.status = f"{item.name}: замкнуто, точек {len(points)}"
        return item
    except Exception:
        for pin in item.pins:
            if pin.preview:workflow.remove_object(pin.preview)
        if helper:
            workflow.remove_object(helper)
        elif curve_data:
            bpy.data.curves.remove(curve_data)
        settings.outlines.remove(len(settings.outlines)-1)
        raise


def delete_outline(settings,index):
    item=settings.outlines[index]
    for obj in [p.preview for p in item.pins]+[item.surface,item.helper,item.pocket_marker,item.diagnostic]:
        if obj:workflow.remove_object(obj)
    settings.outlines.remove(index)
    settings.active=max(0,min(settings.active,len(settings.outlines)-1))


class CT_OT_target(Operator):
    bl_idname, bl_label, bl_options = "contour.use_active", "Использовать выбранный объект", {'REGISTER', 'UNDO'}
    bl_description='Выбрать модель или готовую деталь для реза. У каждого объекта свой план; остальные детали сохраняются'

    def execute(self, context):
        obj = context.active_object
        if not obj or not source_poll(None,obj):
            self.report({'ERROR'}, "Выберите модель или готовую Mesh-деталь")
            return {'CANCELLED'}
        context.scene.contour_settings.source = obj
        return {'FINISHED'}


class CT_OT_plane(Operator):
    bl_idname, bl_label, bl_options = "contour.add_plane", "Добавить плоскость", {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.scene.contour_settings.source is not None and not SESSIONS

    def execute(self, context):
        settings = context.scene.contour_settings
        source = settings.source
        if not source:
            self.report({'ERROR'}, "Сначала выберите исходный объект")
            return {'CANCELLED'}
        item = settings.outlines.add()
        item.uid, item.kind, item.source = uuid.uuid4().hex, 'PLANE', source
        item.name = f"Плоскость {len(settings.outlines):02d}"
        size = max(source.dimensions)*.7
        mesh = bpy.data.meshes.new(item.name)
        mesh.from_pydata([(-size,-size,0),(size,-size,0),(size,size,0),(-size,size,0)], [], [(0,1,2,3)])
        helper = bpy.data.objects.new(item.name, mesh)
        helpers_collection(context, settings).objects.link(helper)
        helper.matrix_world.translation = sum((source.matrix_world @ Vector(c) for c in source.bound_box), Vector())/8
        if context.region_data:
            helper.rotation_euler = context.region_data.view_rotation.to_euler()
        helper.display_type = 'WIRE'
        tag_helper(helper, settings)
        item.helper = helper
        from .data import new_cut_mode
        item.surface_cut_mode=new_cut_mode(settings,'PLANE')
        settings.active = len(settings.outlines)-1
        for obj in context.selected_objects:
            obj.select_set(False)
        helper.select_set(True)
        context.view_layer.objects.active = helper
        settings.status = "G — положение плоскости; R — поворот"
        return {'FINISHED'}


from .capture import CT_OT_draw
from .deform import CT_OT_surface
from .picking import CT_OT_pick_region
from .pocketpreview import CT_OT_pocket_bottom,CT_GGT_pocket_bottom
from .pinmotion import CT_OT_pin_hold


class CT_OT_capture_command(Operator):
    bl_idname,bl_label='contour.capture_command','Завершить рисование'
    command: StringProperty(default='FINISH')

    def execute(self,context):
        for session in SESSIONS:session.command=self.command
        return {'FINISHED'}


def change_outline_kind(context, item, kind):
    """Change the operation on the existing spline and discard its old preview."""
    settings = context.scene.contour_settings
    settings.mode = kind
    settings.surface_cut_mode = item.surface_cut_mode
    if item.kind == kind:
        return
    previous = 'Паз' if item.kind == 'GROOVE' else 'Обводка'
    label = 'Паз' if kind == 'GROOVE' else 'Обводка'
    for name in ('surface', 'pocket_marker', 'diagnostic'):
        obj = getattr(item, name)
        if obj:
            setattr(item, name, None)
            workflow.remove_object(obj)
    item.kind = kind
    if item.name.startswith(previous + ' '):
        item.name = label + item.name[len(previous):]
        item.helper.name = item.name
    item.surface_error = ''
    if 'contour_routed_points' in item.helper:
        del item.helper['contour_routed_points']
    item.helper.hide_set(False)
    for body in workflow.results(settings):
        body.hide_set(True)
    item.source.hide_set(False)
    if kind == 'SURFACE' and not item.pins_initialized:
        from .connectors import add_pin
        try:
            add_pin(context, settings, item)
        except (ValueError, RuntimeError):
            # Pin placement is optional. It can be added manually after conversion.
            item.pins_initialized = True
    for pin in item.pins:
        if pin.preview:
            pin.preview.hide_set(kind == 'GROOVE' or not pin.enabled)


class CT_OT_convert_outline(Operator):
    bl_idname = 'contour.convert_outline'
    bl_label = 'Изменить тип контура'
    bl_description = 'Использовать те же точки для паза или обводки'
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        settings = context.scene.contour_settings
        item = active_outline(settings)
        return (context.mode == 'OBJECT' and not SESSIONS and item is not None
                and item.kind in {'SURFACE', 'GROOVE'} and item.helper and item.source == settings.source)

    def execute(self, context):
        from .feedback import prepare_item
        from . import progress

        settings = context.scene.contour_settings
        item = active_outline(settings)
        kind = 'SURFACE' if item.kind == 'GROOVE' else 'GROOVE'
        try:
            with progress.display(context, 'Формирование стыка' if kind == 'SURFACE' else 'Подготовка паза'):
                progress.report(3, 'Смена типа контура')
                change_outline_kind(context, item, kind)
                progress.report(12, 'Подготовка модели')
                with progress.span(12, 97):
                    prepare_item(context, item)
                if item.surface_error:
                    raise geo.GeometryError(item.surface_error)
        except (ValueError, RuntimeError) as error:
            settings.status = str(error)
            self.report({'WARNING'}, str(error))
        else:
            settings.status = item.name + ': тип изменён, точки сохранены'
        return {'FINISHED'}


class CT_OT_edit(Operator):
    bl_idname, bl_label, bl_options = "contour.edit_outline", "Редактировать контур", {'REGISTER', 'UNDO'}

    def execute(self, context):
        settings = context.scene.contour_settings
        item = active_outline(settings)
        if not item or not item.helper:
            return {'CANCELLED'}
        if context.mode!='OBJECT':
            from .anchors import finish
            finish(context)
            return {'FINISHED'}
        if item.kind in {'SURFACE','GROOVE'} and not bpy.app.background:
            result=bpy.ops.contour.draw_outline('INVOKE_DEFAULT',edit_uid=item.uid)
            return {'FINISHED'} if result=={'RUNNING_MODAL'} else result
        for obj in context.selected_objects:
            obj.select_set(False)
        if settings.source:
            settings.source.hide_set(False)
        for obj in workflow.results(settings):
            obj.hide_set(True)
        for pin in item.pins:
            if pin.preview:pin.preview.hide_set(True)
        item.helper.hide_set(False)
        item.helper.select_set(True)
        context.view_layer.objects.active = item.helper
        if item.kind != 'PLANE':
            item.helper.data.splines[0].use_cyclic_u = item.kind!='CURVE'
            bpy.ops.object.mode_set(mode='EDIT')
            from .anchors import begin
            begin(context,item)
        return {'FINISHED'}


class CT_OT_finish_edit(Operator):
    bl_idname,bl_label,bl_options='contour.finish_edit','Готово · выйти из редактирования',{'REGISTER','UNDO'}

    def execute(self,context):
        from .anchors import finish
        finish(context)
        return {'FINISHED'}


class CT_OT_pin(Operator):
    bl_idname,bl_label,bl_options='contour.pin_action','Настроить шип',{'REGISTER','UNDO'}
    action: StringProperty(default='SELECT')

    @classmethod
    def description(cls,context,properties):
        return {'CENTER':'Переместить шип в центр стыка, сохранив ручной поворот, масштаб и форму',
                'SELECT':'Выбрать шип в 3D. Держите G и двигайте мышь для перемещения, R — для вращения; отпустите клавишу, чтобы применить',
                'ADD':'Добавить ещё один шип на этот разрез; выберите его и переместите удержанием G',
                'REMOVE':'Удалить текущий шип',
                'PREV':'Выбрать предыдущий шип в панели и в 3D',
                'NEXT':'Выбрать следующий шип в панели и в 3D',
                'FIT':'Подобрать размер и начальное положение шипа по геометрии стыка'}.get(properties.action,'Настроить шип')

    def execute(self,context):
        from . import connectors
        from .projections import world_matrix
        settings=context.scene.contour_settings
        item=active_outline(settings)
        if not item or item.kind=='GROOVE':return {'CANCELLED'}
        if self.action=='ADD':
            connectors.add_pin(context,settings,item)
            return {'FINISHED'}
        if not item.pins:return {'CANCELLED'}
        if self.action in {'PREV','NEXT'}:
            item.active_pin=(item.active_pin+(1 if self.action=='NEXT' else -1))%len(item.pins)
            from .pinmotion import select_pin
            select_pin(context,item,item.pins[item.active_pin])
            return {'FINISHED'}
        item.active_pin=max(0,min(item.active_pin,len(item.pins)-1))
        pin=item.pins[item.active_pin]
        if self.action=='REMOVE':
            if pin.preview:workflow.remove_object(pin.preview)
            item.pins.remove(item.active_pin)
            item.active_pin=max(0,item.active_pin-1)
            return {'FINISHED'}
        if not pin.preview:return {'CANCELLED'}
        if self.action=='FIT':
            connectors.fit_pin(context,item,pin,force=True)
        elif self.action=='SNAP':
            pin.attach_to_surface=True
            connectors.attach_pin_centers(context,item)
        elif self.action=='CENTER':
            from .pinmotion import recenter
            recenter(context,item,pin)
        elif self.action in {'SELECT','ROTATE'}:
            from .pinmotion import select_pin
            select_pin(context,item,pin)
            if self.action=='ROTATE' and context.area and context.area.type=='VIEW_3D':
                context.space_data.show_gizmo=True
                context.space_data.show_gizmo_object_rotate=True
                bpy.ops.wm.tool_set_by_id(name='builtin.rotate')
        return {'FINISHED'}


class CT_OT_remove(Operator):
    bl_idname, bl_label, bl_options = "contour.remove_outline", "Удалить обводку", {'REGISTER', 'UNDO'}

    def execute(self, context):
        settings = context.scene.contour_settings
        item = active_outline(settings)
        if item:
            delete_outline(settings,settings.active)
        return {'FINISHED'}


class CT_OT_build(Operator):
    bl_idname, bl_label, bl_options = "contour.build", "Построить результат", {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        settings=context.scene.contour_settings
        return (context.mode == 'OBJECT' and settings.source is not None and not SESSIONS
                and not any(i.enabled and i.kind != 'SURFACE' and i.surface_error for i in settings.outlines))

    def execute(self, context):
        settings = context.scene.contour_settings
        window=context.window
        if window:window.cursor_modal_set('WAIT')
        try:
            from . import progress
            with progress.display(context, 'Построение результата'):
                workflow.build(context, settings)
        except Exception as error:
            settings.status = str(error)
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        finally:
            if window:window.cursor_modal_restore()
        self.report({'INFO'}, settings.status)
        return {'FINISHED'}


class CT_OT_inserts(Operator):
    bl_idname, bl_label, bl_options = 'contour.toggle_inserts', 'Видимость вставок', {'UNDO'}

    def execute(self, context):
        objects=[o for o in workflow.results(context.scene.contour_settings) if o.get('contour_is_insert')]
        hidden=any(not o.hide_get() for o in objects)
        for obj in objects:obj.hide_set(hidden)
        return {'FINISHED'}


class CT_OT_source(Operator):
    bl_idname, bl_label, bl_options = "contour.show_source", "Показать исходник", {'REGISTER', 'UNDO'}

    def execute(self, context):
        settings = context.scene.contour_settings
        if settings.source:
            settings.source.hide_set(False)
            for obj in workflow.results(settings):
                obj.hide_set(True)
        return {'FINISHED'}


class CT_OT_export_options(Operator):
    bl_idname,bl_label='contour.choose_export_collection','Экспорт коллекции'
    bl_description='Выбрать коллекцию и экспортировать все её Mesh-объекты, включая вложенные коллекции'

    def invoke(self,context,_event):
        settings=context.scene.contour_settings
        if not settings.export_collection:
            active=context.active_object
            settings.export_collection=active.users_collection[0] if active and active.users_collection else context.collection
        return context.window_manager.invoke_props_dialog(self,width=390)

    def draw(self,context):
        from .exporting import models
        layout=self.layout;settings=context.scene.contour_settings
        layout.prop(settings,'export_collection',text='Коллекция')
        layout.label(text='Все Mesh-модели, включая вложенные')
        layout.label(text='Скрытые модели тоже экспортируются')
        layout.label(text=f'Моделей: {len(models(settings.export_collection))} · каждая в отдельный файл')
        layout.row(align=True).prop(context.scene.contour_settings,'export_format',expand=True)
        layout.prop(settings,'export_scale_factor',text='Масштаб всех моделей')
        layout.label(text='1 — исходный · 0.5 — вдвое меньше · 2 — вдвое больше')
        layout.label(text='Далее — выбор папки',icon='FILE_FOLDER')

    def execute(self,context):
        from .exporting import models
        if not models(context.scene.contour_settings.export_collection):
            self.report({'ERROR'},'Выберите коллекцию с Mesh-объектами')
            return {'CANCELLED'}
        result=bpy.ops.contour.export_parts('INVOKE_DEFAULT')
        return {'FINISHED'} if result=={'RUNNING_MODAL'} else result


class CT_OT_export(Operator):
    bl_idname, bl_label = 'contour.export_parts', 'Экспорт коллекции'
    bl_description='Экспортировать все Mesh-объекты выбранной коллекции, включая вложенные и скрытые'
    directory: StringProperty(subtype='DIR_PATH')

    @classmethod
    def poll(cls,context):return context.mode=='OBJECT'

    def invoke(self, context, _event):
        self.directory = context.scene.contour_settings.export_directory
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def draw(self,context):
        from .exporting import models
        s=context.scene.contour_settings
        self.layout.label(text=s.export_collection.name if s.export_collection else 'Коллекция не выбрана',icon='OUTLINER_COLLECTION')
        self.layout.label(text=f'Все модели: {len(models(s.export_collection))}')
        self.layout.label(text='Включая вложенные и скрытые')
        self.layout.row(align=True).prop(s,'export_format',expand=True)
        self.layout.prop(s,'export_scale_factor',text='Масштаб всех моделей')

    def execute(self, context):
        from .exporting import models,write
        settings = context.scene.contour_settings
        objects = models(settings.export_collection)
        if not objects:
            self.report({'ERROR'},'Выберите коллекцию с Mesh-объектами')
            return {'CANCELLED'}
        if not self.directory:
            self.report({'ERROR'}, 'Выберите папку экспорта')
            return {'CANCELLED'}
        directory = os.path.abspath(bpy.path.abspath(self.directory))
        if not os.path.isdir(directory):
            self.report({'ERROR'}, 'Выберите существующую папку')
            return {'CANCELLED'}
        from bpy.path import clean_name
        suffix = settings.export_format.lower()
        paths = [os.path.join(directory, clean_name(obj.name)+'.'+suffix) for obj in objects]
        if len({os.path.normcase(path) for path in paths}) != len(paths) or any(os.path.exists(path) for path in paths):
            self.report({'ERROR'}, 'Файлы уже существуют: выберите другую папку или переименуйте модели')
            return {'CANCELLED'}
        try:
            write(context,objects,paths,settings.export_format)
            settings.export_directory = directory
            self.report({'INFO'}, f'Коллекция «{settings.export_collection.name}»: экспортировано моделей {len(paths)}')
            return {'FINISHED'}
        except Exception as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}


class CT_OT_community(Operator):
    bl_idname, bl_label = 'contour.community_link','Открыть страницу автора'
    service:EnumProperty(items=[('YOUTUBE','YouTube','Канал AurumWise'),('BOOSTY','Boosty','Страница AurumWise')])

    @classmethod
    def description(cls,context,properties):
        from .metadata import COMMUNITY_LINKS
        label,url,hint=COMMUNITY_LINKS[properties.service]
        return label+': '+hint+' · '+url

    def execute(self, _context):
        from .metadata import COMMUNITY_LINKS
        return bpy.ops.wm.url_open(url=COMMUNITY_LINKS[self.service][1])


CLASSES = (CT_OT_tool, CT_OT_visibility, CT_OT_target, CT_OT_plane, CT_OT_draw, CT_OT_capture_command, CT_OT_surface, CT_OT_pick_region, CT_OT_pocket_bottom, CT_GGT_pocket_bottom, CT_OT_edit, CT_OT_convert_outline, CT_OT_finish_edit, CT_OT_pin, CT_OT_pin_hold, CT_OT_remove,
           CT_OT_build, CT_OT_inserts, CT_OT_source, CT_OT_export_options, CT_OT_export, CT_OT_community)


def cancel_sessions():
    from . import anchors
    anchors.EDITING=None
    for session in list(SESSIONS):
        session.cleanup()


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    from .pinmotion import register_keymaps
    register_keymaps()


def unregister():
    from .pinmotion import unregister_keymaps
    unregister_keymaps()
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
