# SPDX-License-Identifier: GPL-3.0-or-later
"""Two distinct gestures: an open camera stroke or closed surface clicks."""
import uuid
from math import cos,sin,tau
import bpy
import gpu
from bpy.types import Operator
from bpy.props import StringProperty
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Vector
from . import geometry as geo
from .projections import source_corners


def remaining_connection(session):
    return (getattr(session,'mode','')=='SURFACE' and
            getattr(getattr(session,'live',None),'reason','')=='CONNECTED')


def can_advance_contact(session):
    return remaining_connection(session) and len(session.completed)+1<session.total


def prepared_points(points,matrix,tree,tolerance,bind=False):
    """Check the coordinates that will actually be stored by the final helper."""
    points=geo.clean_loop(points,tolerance)
    inverse=matrix.inverted()
    points=[matrix@(inverse@p) for p in points]
    if bind:
        points=[matrix@(inverse@tree.find_nearest(p)[0]) for p in points]
    # outlines_world projects the stored helper to the skin once more.
    return [tree.find_nearest(p)[0] for p in points]


class CT_OT_draw(Operator):
    bl_idname,bl_label,bl_options='contour.draw_outline','Нарисовать разрез',{'REGISTER','UNDO'}
    edit_uid: StringProperty(options={'HIDDEN'})

    @classmethod
    def poll(cls,context):
        return context.area and context.area.type=='VIEW_3D' and context.mode=='OBJECT'

    def invoke(self,context,_event):
        from .actions import SESSIONS
        from .workflow import results
        self.settings=context.scene.contour_settings
        self.source=self.settings.source
        if not self.source:
            self.report({'ERROR'},'Выберите исходную модель пипеткой');return {'CANCELLED'}
        if SESSIONS:
            self.report({'WARNING'},'Сначала завершите текущую линию');return {'CANCELLED'}
        self.edit_item=next((i for i in self.settings.outlines if i.uid==self.edit_uid),None)
        self.editing=self.edit_item is not None
        self.mode=self.edit_item.kind if self.editing else self.settings.mode
        self.status_before=self.settings.status
        self.selection_before=list(context.selected_objects)
        self.active_before=context.view_layer.objects.active
        from .data import active_outline
        selected=active_outline(self.settings)
        if selected and selected.kind!='GROOVE' and selected.pins:
            pin=selected.pins[min(selected.active_pin,len(selected.pins)-1)]
            self.settings.connector_enabled=pin.enabled
            self.settings.connector_shape=pin.shape
            self.settings.connector_width_mm,self.settings.connector_length_mm=pin.width_mm,pin.length_mm
            self.settings.connector_clearance_mm,self.settings.connector_side=pin.clearance_mm,pin.side
        self.projected=self.mode in {'PLANE','CURVE'}
        self.method=('POLYLINE' if self.mode=='CURVE' and self.settings.curve_input=='POINTS' else 'FREEHAND') if self.projected else self.settings.input_method
        self.total=self.settings.contour_count if self.mode in {'SURFACE','GROOVE'} and not self.editing else 1
        self.area=context.area
        self.region=next((r for r in self.area.regions if r.type=='WINDOW'),None)
        self.rv3d=context.space_data.region_3d
        if not self.region:return {'CANCELLED'}
        self.direction=self.rv3d.view_rotation@Vector((0,0,-1))
        self.right=self.rv3d.view_rotation@Vector((1,0,0))
        self.up=self.rv3d.view_rotation@Vector((0,1,0))
        self.camera=self.rv3d.view_matrix.inverted().translation.copy()
        self.perspective=self.rv3d.is_perspective
        self.reference=sum(source_corners(self.source),Vector())/8
        self.visibility=[(o,o.hide_get()) for o in [self.source]+results(self.settings)]
        if self.editing:
            for obj in [self.edit_item.helper,self.edit_item.surface,self.edit_item.diagnostic]+[p.preview for p in self.edit_item.pins]:
                if obj:self.visibility.append((obj,obj.hide_get()));obj.hide_set(True)
        self.source.hide_set(False)
        for obj in results(self.settings):obj.hide_set(True)
        context.view_layer.update()
        if self.projected:
            corners=source_corners(self.source)
            self.scale=max((a-b).length for a in corners for b in corners)
            self.tree=None;self.preview_mesh=None
        else:
            mesh=geo.snapshot(self.source,context.evaluated_depsgraph_get())
            self.tree,self.scale=geo.mesh_bvh(mesh),geo.extent(mesh)
            self.preview_mesh=mesh
        self.points,self.completed,self.down,self.missed=[],[],False,False
        self.click_warning=''
        self.drag_target=None
        if self.editing:
            from .projections import world_matrix
            spline=self.edit_item.helper.data.splines[0]
            controls=spline.bezier_points if spline.type=='BEZIER' else spline.points
            matrix=world_matrix(self.edit_item.helper)
            self.points=[matrix@Vector(p.co[:3]) if self.projected else self.tree.find_nearest(matrix@Vector(p.co[:3]))[0] for p in controls]
            self.method='POLYLINE'
        self.live=None
        if not self.projected:
            from .feedback import LivePreview
            from .data import effective_cut_mode
            mode=effective_cut_mode(self.edit_item) if self.editing else self.settings.surface_cut_mode
            smoothing=self.edit_item.surface_smoothing if self.editing else 8
            seed=self.source.matrix_world@Vector(self.edit_item.pocket_seed) if self.editing and self.edit_item.pocket_seed_set else None
            self.live=LivePreview(mesh,mode,smoothing,self.mode,self.tree,seed)
            self.refresh_live()
            if self.editing:self.live.restore(self.edit_item)
            self.live.enable_async()
        self.finish_requested=False
        self.command=None
        self.timer=context.window_manager.event_timer_add(.1,window=context.window)
        self.handler=bpy.types.SpaceView3D.draw_handler_add(self.draw_overlay,(),'WINDOW','POST_VIEW')
        self.node_handler=bpy.types.SpaceView3D.draw_handler_add(self.draw_nodes,(),'WINDOW','POST_PIXEL')
        self.header()
        context.window_manager.modal_handler_add(self)
        SESSIONS.add(self)
        return {'RUNNING_MODAL'}

    def header(self):
        if self.projected:
            text=(('Кривая · ЛКМ: точки от края до края · Enter: завершить · Esc: отмена') if self.method=='POLYLINE' else
                  ('Плоскость' if self.mode=='PLANE' else 'Кривая')+' · зажмите ЛКМ вне модели, проведите через неё и отпустите · Esc: отмена')
        else:
            text=f'Контур {len(self.completed)+1}/{self.total} · Ctrl + ЛКМ: двигать узел · ЛКМ: добавить · Enter: готово · Esc: отмена'
        self.area.header_text_set(text)
        self.area.tag_redraw()

    def refresh_live(self):
        if self.live:
            from .projections import world_matrix
            matrix=world_matrix(self.edit_item.helper if self.editing else self.source)
            tolerance=max(self.source.dimensions.length,1e-5)*(1e-7 if self.editing else 1e-6)
            loops=[]
            for points in self.completed+[self.points]:
                try:loop=prepared_points(points,matrix,self.tree,tolerance,bind=not self.editing) if len(points)>=3 else points
                except geo.GeometryError:loop=points
                loops.append(loop)
            if self.live.update(loops):self.finish_requested=False
            self.area.tag_redraw()

    def hit(self,event,require_region=False):
        xy=(event.mouse_x-self.region.x,event.mouse_y-self.region.y)
        if require_region and not (0<=xy[0]<self.region.width and 0<=xy[1]<self.region.height):return None
        # Ortho origins based on a distant clip plane lose precision. Rebase
        # the ray just ahead of the source bounds instead of the far clip.
        origin=view3d_utils.region_2d_to_origin_3d(self.region,self.rv3d,xy,clamp=None if self.rv3d.is_perspective else 0.)
        direction=view3d_utils.region_2d_to_vector_3d(self.region,self.rv3d,xy)
        if not self.projected and not self.rv3d.is_perspective:
            origin=origin-direction*origin.dot(direction)+direction*(self.reference.dot(direction)-self.scale*2)
        if self.projected:
            divisor=direction.dot(self.direction)
            if abs(divisor)<1e-8:return None
            return origin+direction*((self.reference-origin).dot(self.direction)/divisor)
        return self.tree.ray_cast(origin,direction)[0]

    def draw_overlay(self):
        if bpy.context.area!=self.area:return
        if self.live:self.live.draw()
        lines=[(loop+[loop[0]],(.4,.8,1,1)) for loop in self.completed]
        if len(self.points)>1:
            current=self.points+([self.points[0]] if not self.projected and len(self.points)>2 else [])
            lines.append((current,(1,.45,.08,1)))
        if not lines:return
        shader=gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        gpu.state.blend_set('ALPHA');gpu.state.depth_test_set('NONE')
        try:
            for points,color in lines:
                shader.bind()
                shader.uniform_float('viewportSize',gpu.state.viewport_get()[2:])
                shader.uniform_float('lineWidth',2.)
                shader.uniform_float('color',color)
                batch_for_shader(shader,'LINE_STRIP',{'pos':points}).draw(shader)
        finally:
            gpu.state.depth_test_set('LESS_EQUAL');gpu.state.blend_set('NONE')

    def draw_nodes(self):
        """Pixel-sized, outlined markers stay readable against any model."""
        if bpy.context.area!=self.area:return
        groups=[]
        for loop in self.completed:
            groups.append((loop,(.4,.8,1,1)))
        if self.points:groups.append((self.points,(1,.45,.08,1)))
        if not groups:return
        ui_scale=bpy.context.preferences.system.ui_scale
        shader=gpu.shader.from_builtin('UNIFORM_COLOR')
        previous_depth=gpu.state.depth_test_get()
        previous_blend=gpu.state.blend_get()
        gpu.state.depth_test_set('NONE');gpu.state.blend_set('ALPHA')
        def discs(centers,radius,color):
            vertices=[]
            radius*=ui_scale
            for p in centers:
                for i in range(20):
                    a,b=tau*i/20,tau*(i+1)/20
                    vertices.extend(((p.x,p.y),(p.x+radius*cos(a),p.y+radius*sin(a)),
                                     (p.x+radius*cos(b),p.y+radius*sin(b))))
            if vertices:
                shader.bind();shader.uniform_float('color',color)
                batch_for_shader(shader,'TRIS',{'pos':vertices}).draw(shader)
        try:
            active=[]
            for points,color in groups:
                display=points
                if self.projected and self.method=='FREEHAND':display=[points[0]]+([points[-1]] if len(points)>1 else [])
                projected=[view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,p) for p in display]
                visible=[p for p in projected if p is not None]
                discs(visible,6.5,(.035,.035,.035,1))
                discs(visible,4.5,color)
                if points is self.points:active=projected
            if active and active[0] is not None:
                discs([active[0]],8,(.035,.035,.035,1))
                discs([active[0]],5.5,(.35,1,.45,1))
            if len(active)>1 and active[-1] is not None:
                discs([active[-1]],4.5,(1,1,1,1))
        finally:
            gpu.state.depth_test_set(previous_depth);gpu.state.blend_set(previous_blend)

    def cleanup(self,restore=True):
        from .actions import SESSIONS
        if getattr(self,'handler',None):
            bpy.types.SpaceView3D.draw_handler_remove(self.handler,'WINDOW');self.handler=None
        if getattr(self,'node_handler',None):
            bpy.types.SpaceView3D.draw_handler_remove(self.node_handler,'WINDOW');self.node_handler=None
        if getattr(self,'timer',None):
            bpy.context.window_manager.event_timer_remove(self.timer);self.timer=None
        if getattr(self,'live',None):self.live.close()
        if getattr(self,'preview_mesh',None):
            bpy.data.meshes.remove(self.preview_mesh);self.preview_mesh=None
        self.live=None
        if getattr(self,'area',None):
            self.area.header_text_set(None);self.area.tag_redraw()
        if restore:
            for obj,hidden in getattr(self,'visibility',[]):
                if obj and obj.name in bpy.data.objects:obj.hide_set(hidden)
            self.settings.status=self.status_before
            for obj in self.selection_before:
                if obj and obj.name in bpy.data.objects and not obj.hide_get():obj.select_set(True)
            if self.active_before and self.active_before.name in bpy.data.objects:
                bpy.context.view_layer.objects.active=self.active_before
        SESSIONS.discard(self)

    def cancel(self,_context):self.cleanup()

    def switch_kind(self, kind):
        if self.projected or not self.live or kind == self.mode:
            return
        self.mode = kind
        self.live.kind = kind
        self.live.seed = (self.source.matrix_world @ Vector(self.edit_item.pocket_seed)
                          if kind == 'GROOVE' and self.editing and self.edit_item.pocket_seed_set else None)
        self.live.signature = None
        self.refresh_live()
        self.live.validate(immediate=True)
        self.header()

    def finish(self,context):
        from .actions import add_outline,change_outline_kind,delete_outline
        from .previews import create_projected
        from . import progress
        from .feedback import prepare_item
        def apply_preview(item, proof):
            title='Формирование стыка' if item.kind=='SURFACE' else 'Подготовка паза'
            try:
                with progress.display(context,title):
                    prepare_item(context,item,verified=proof)
                    if item.surface_error:
                        raise geo.GeometryError(item.surface_error)
            except (ValueError,RuntimeError) as error:
                self.report({'WARNING'},str(error))
        start=len(self.settings.outlines)
        if not self.projected and len(self.points)<3:
            self.report({'WARNING'},'Нужно минимум три точки; продолжите редактирование')
            return {'RUNNING_MODAL'}
        live=getattr(self,'live',None)
        if live and not self.projected:
            if live.worker and live.pending:
                self.finish_requested=True;live.validate(immediate=True);self.area.tag_redraw()
                return {'RUNNING_MODAL'}
            if live.error and not can_advance_contact(self):
                self.finish_requested=False;self.report({'WARNING'},'Исправьте красный участок. Контур остаётся в редакторе.')
                self.area.tag_redraw();return {'RUNNING_MODAL'}
        try:
            verified=[live.verified(i) for i in range(len(live.loops))] if live and hasattr(live,'verified') else []
            if self.editing and self.total==1:
                replace_points(self.edit_item,self.points)
                if live and self.edit_item.kind != self.mode:
                    change_outline_kind(context,self.edit_item,self.mode)
                self.edit_item.helper.hide_set(False)
                for pin in self.edit_item.pins:
                    if pin.preview:pin.preview.hide_set(self.edit_item.kind=='GROOVE' or not pin.enabled)
                self.settings.status=self.edit_item.name+': контур изменён'
                if self.edit_item.kind in {'SURFACE','GROOVE'}:
                    apply_preview(self.edit_item,verified[0] if verified else None)
            elif self.projected:
                create_projected(context,self.settings,self.points,self.direction,self.right,self.up,self.camera,self.perspective)
            else:
                if self.missed:raise geo.GeometryError('Линия ушла с поверхности. Повторите текущий контур')
                points=geo.clean_loop(self.points,self.scale*1e-6)
                self.completed.append(points)
                self.points=[];self.down=False;self.missed=False
                if len(self.completed)<self.total:
                    self.settings.status=f'Замкнуто {len(self.completed)}/{self.total}; прокликайте следующий контур'
                    self.refresh_live()
                    self.header();return {'RUNNING_MODAL'}
                batch=uuid.uuid4().hex
                loops=self.completed
                if live and hasattr(self,'mode'):
                    self.settings.mode=self.mode
                    self.settings.surface_cut_mode=live.mode
                if self.editing:
                    replace_points(self.edit_item,loops[0])
                    if live and self.edit_item.kind != self.mode:
                        change_outline_kind(context,self.edit_item,self.mode)
                    self.edit_item.helper.hide_set(False)
                    self.edit_item.batch_uid=batch
                    apply_preview(self.edit_item,verified[0] if verified else None)
                    for pin in self.edit_item.pins:
                        if pin.preview:pin.preview.hide_set(self.edit_item.kind=='GROOVE' or not pin.enabled)
                    loops=loops[1:]
                for index,loop in enumerate(loops,start=1 if self.editing else 0):
                    # Surface contacts preserve the clicked polygon on the skin;
                    # they are not converted into camera-facing Bezier sheets.
                    item=add_outline(context,self.settings,loop,method='FREEHAND')
                    item.batch_uid=batch
                    if item.kind in {'SURFACE','GROOVE'}:
                        apply_preview(item,verified[index] if index<len(verified) else None)
                invalid=sum(bool(i.surface_error) for i in self.settings.outlines[start:])
                self.settings.status=(f'Контуры сохранены. Требуют правки: {invalid}' if invalid else
                                      f'Готово замкнутых контуров: {self.total}. Постройте результат')
        except (ValueError,RuntimeError) as error:
            while len(self.settings.outlines)>start:delete_outline(self.settings,len(self.settings.outlines)-1)
            self.report({'ERROR'},str(error));self.cleanup();self.settings.status=str(error);return {'CANCELLED'}
        self.cleanup(restore=False)
        return {'FINISHED'}

    def modal(self,context,event):
        command=self.command;self.command=None
        if command=='CANCEL' or (event.type in {'ESC','RIGHTMOUSE','TAB'} and event.value=='PRESS'):
            self.cleanup();return {'CANCELLED'}
        if command=='FINISH':return self.finish(context)
        if command in {'SET_SURFACE','SET_GROOVE'}:
            self.switch_kind(command[4:])
            return {'RUNNING_MODAL'}
        if command=='ADD_CONTACT':
            if (remaining_connection(self) and not self.live.pending and len(self.points)>=3):
                self.total=max(self.total,len(self.completed)+2)
                return self.finish(context)
            return {'RUNNING_MODAL'}
        if event.type=='TIMER':
            if not self.down and self.drag_target is None and self.live and self.live.validate():self.area.tag_redraw()
            if getattr(self,'finish_requested',False) and self.live and not self.live.pending:
                self.finish_requested=False
                if self.live.checked or can_advance_contact(self):return self.finish(context)
                if self.live.error:self.report({'WARNING'},'Стык не прошёл проверку. Исправьте красный участок.')
            return {'RUNNING_MODAL'}
        if self.live and event.type in {'MOUSEMOVE','LEFTMOUSE','MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE','NDOF_MOTION'}:
            self.live.touch()
        if self.drag_target is not None:
            if event.type=='MOUSEMOVE':
                point=self.hit(event,require_region=True)
                if point is not None:
                    points,index=self.drag_target;points[index]=point
                    self.refresh_live()
            if event.type=='LEFTMOUSE' and event.value=='RELEASE':self.drag_target=None
            return {'RUNNING_MODAL'}
        ui=next((r for r in self.area.regions if r.type=='UI' and r.width>1),None)
        if not self.down and (event.mouse_x<self.region.x or event.mouse_y<self.region.y or
                             event.mouse_y>=self.region.y+self.region.height or
                             (ui and ui.x<=event.mouse_x<ui.x+ui.width)):
            return {'PASS_THROUGH'}
        if event.type in {'RET','NUMPAD_ENTER'} and event.value=='PRESS':return self.finish(context)
        if event.type=='BACK_SPACE' and event.value=='PRESS':
            if self.points:self.points.pop()
            elif self.completed:self.points=self.completed.pop()
            self.refresh_live()
            self.header();return {'RUNNING_MODAL'}
        if event.type=='LEFTMOUSE' and event.value in {'PRESS','DOUBLE_CLICK'}:
            if (not self.projected or self.method=='POLYLINE') and (event.ctrl or self.editing):
                mouse=Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y))
                candidates=[]
                for points in [self.points]+self.completed:
                    for index,position in enumerate(points):
                        screen=view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,position)
                        if screen is not None:candidates.append(((screen-mouse).length,points,index))
                if candidates:
                    distance,points,index=min(candidates,key=lambda value:value[0])
                    if distance<16*context.preferences.system.ui_scale:
                        self.drag_target=(points,index);return {'RUNNING_MODAL'}
                if event.ctrl:return {'RUNNING_MODAL'}
            point=self.hit(event,require_region=True)
            if point is not None:
                self.click_warning=''
                if not self.projected and self.method=='POLYLINE' and len(self.points)>2:
                    start=view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,self.points[0])
                    xy=Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y))
                    if start is not None and (start-xy).length<12 and (point-self.points[0]).length<self.scale*.015:return self.finish(context)
                if not self.points or (point-self.points[-1]).length>self.scale*1e-6:self.points.append(point)
                self.down=True;self.refresh_live();self.area.tag_redraw()
            else:
                self.click_warning='Нет попадания в поверхность выбранной модели'
                self.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type=='MOUSEMOVE' and self.down and self.method=='FREEHAND':
            point=self.hit(event)
            if point is None:self.missed=True
            elif self.mode=='PLANE':
                self.points=self.points[:1]+[point]
            elif not self.points or (point-self.points[-1]).length>self.scale*.0015:self.points.append(point)
            self.refresh_live();self.area.tag_redraw();return {'RUNNING_MODAL'}
        if event.type=='LEFTMOUSE' and event.value=='RELEASE':
            was_down=self.down;self.down=False
            if self.projected and self.method=='FREEHAND' and was_down:
                point=self.hit(event)
                if point is not None:
                    if self.mode=='PLANE':self.points=self.points[:1]+[point]
                    elif not self.points or (point-self.points[-1]).length>1e-8:self.points.append(point)
                return self.finish(context)
            if not self.projected and self.method=='FREEHAND' and len(self.points)>2:return self.finish(context)
            return {'RUNNING_MODAL'}
        if event.type in {'MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE','NDOF_MOTION'}:
            return {'RUNNING_MODAL'} if self.projected else {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}


def replace_points(item,points):
    from .projections import world_matrix
    from .workflow import remove_object
    points=geo.clean_loop(points,max(item.source.dimensions.length,1e-5)*1e-7)
    matrix=world_matrix(item.helper)
    spline=item.helper.data.splines[0]
    controls=spline.bezier_points if spline.type=='BEZIER' else spline.points
    old=[matrix@Vector(p.co[:3]) for p in controls]
    if len(old)==len(points) and all((a-b).length<max(item.source.dimensions.length,1e-5)*1e-6 for a,b in zip(old,points)):return False
    inverse=world_matrix(item.helper).inverted()
    item.helper.data.splines.clear()
    spline=item.helper.data.splines.new('POLY');spline.points.add(len(points)-1)
    for control,point in zip(spline.points,points):control.co=(*(inverse@point),1)
    spline.use_cyclic_u=True
    if item.surface:remove_object(item.surface);item.surface=None
    if item.kind=='GROOVE':
        item.pocket_seed_set=False
        if item.pocket_marker:remove_object(item.pocket_marker);item.pocket_marker=None
    return True
