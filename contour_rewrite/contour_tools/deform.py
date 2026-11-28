# SPDX-License-Identifier: GPL-3.0-or-later
"""Soft contact-surface strokes. The routed rim is never editable."""
from math import cos,sin,tau
import bpy,gpu
from bpy.types import Operator
from bpy.props import StringProperty
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Vector
from . import caps,geometry as geo
from .data import active_outline
from .projections import world_matrix


def displace(mesh,count,original,weights,direction,amount,smoothing=False):
    neighbors=[set() for _ in mesh.vertices] if smoothing else None
    if smoothing:
        for edge in mesh.edges:
            a,b=edge.vertices;neighbors[a].add(b);neighbors[b].add(a)
    for i in range(count,len(original)):
        if smoothing and neighbors[i]:
            average=sum((original[j] for j in neighbors[i]),Vector())/len(neighbors[i])
            delta=direction*(average-original[i]).dot(direction)*min(.9,abs(amount))
        else:delta=direction*amount
        mesh.vertices[i].co=original[i]+delta*weights[i]
    mesh.update()


def clamp_stroke(mesh,count,original,direction,amounts):
    """Keep each height inside the solid interval through its initial point."""
    denominator=max(direction.length_squared,1e-30)
    for i in range(count,len(original)):
        low,high=amounts[i]
        amount=(mesh.vertices[i].co-original[i]).dot(direction)/denominator
        mesh.vertices[i].co=original[i]+direction*min(high,max(low,amount))
    mesh.update()


class CT_OT_surface(Operator):
    bl_idname,bl_label,bl_options='contour.contact_surface','Поверхность реза',{'REGISTER','UNDO'}
    action:StringProperty(default='PREVIEW')

    @classmethod
    def description(cls,context,properties):
        return {'TOGGLE':'Показать или скрыть поверхность будущего стыка на исходной модели. При показе готовые детали временно скрываются',
                'PREVIEW':'Показать поверхность будущего стыка на исходной модели',
                'SMOOTH':'Сгладить поверхность будущего стыка',
                'BRUSH':'Изменить форму стыка мягкой кистью: ЛКМ — изгиб, Shift — сглаживание',
                'RESET':'Вернуть исходную форму поверхности стыка'}.get(properties.action,'Поверхность будущего стыка')

    @classmethod
    def poll(cls,context):
        from .actions import SESSIONS
        item=active_outline(context.scene.contour_settings)
        return context.mode=='OBJECT' and item is not None and item.kind=='SURFACE' and not SESSIONS

    def execute(self,context):
        item=active_outline(context.scene.contour_settings)
        try:
            if self.action=='TOGGLE' and item.surface and not item.surface.hide_get():
                item.surface.hide_set(True);context.scene.contour_settings.status='Поверхность будущего стыка скрыта'
                return {'FINISHED'}
            if self.action=='SMOOTH':item.surface_smoothing=min(64,item.surface_smoothing+8)
            if self.action=='RESET':item.surface_smoothing=8
            obj=caps.prepare(context,item,force=self.action in {'RESET','SMOOTH'},keep_deformation=self.action=='SMOOTH')
            if self.action=='SMOOTH':caps.smooth(obj.data,obj['contour_boundary_count'],iterations=24)
            from .connectors import attach_pin_centers
            attach_pin_centers(context,item)
            context.scene.contour_settings.source.hide_set(False)
            from .workflow import results
            for body in results(context.scene.contour_settings):body.hide_set(True)
            context.scene.contour_settings.status='Гладкая поверхность: край закреплён; форма используется при разрезе'
            return {'FINISHED'}
        except (ValueError,RuntimeError) as error:
            self.report({'ERROR'},str(error));return {'CANCELLED'}

    def invoke(self,context,event):
        if self.action!='BRUSH':return self.execute(context)
        if self.execute(context)!={'FINISHED'}:return {'CANCELLED'}
        from .actions import SESSIONS
        self.item=active_outline(context.scene.contour_settings);self.obj=self.item.surface
        self.area=context.area;self.region=next(r for r in self.area.regions if r.type=='WINDOW')
        self.rv3d=context.space_data.region_3d
        self.count=self.obj['contour_boundary_count']
        self.initial=[v.co.copy() for v in self.obj.data.vertices]
        self.was_deformed=self.obj.get('contour_deformed',False)
        source_mesh=geo.snapshot(self.item.source,context.evaluated_depsgraph_get())
        try:self.source_tree,self.epsilon=geo.mesh_bvh(source_mesh),geo.extent(source_mesh)*1e-6
        finally:bpy.data.meshes.remove(source_mesh)
        self.history=[];self.stroke=None;self.radius=80.
        self.cursor=Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y))
        self.surface_edit=True;self.editing=False;self.completed=[];self.total=1;self.command=None
        self.timer=context.window_manager.event_timer_add(.1,window=context.window)
        self.handler=bpy.types.SpaceView3D.draw_handler_add(self.draw_circle,(),'WINDOW','POST_PIXEL')
        self.area.header_text_set('Мягкая кисть · ЛКМ + движение вверх/вниз: изгиб · Shift: сгладить · колесо: радиус · Ctrl+Z: шаг назад · Enter: готово · Esc: отмена')
        SESSIONS.add(self);context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def draw_circle(self):
        if bpy.context.area!=self.area:return
        r=self.radius;center=self.cursor
        points=[(center.x+r*cos(tau*i/64),center.y+r*sin(tau*i/64)) for i in range(65)]
        shader=gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        old_depth=gpu.state.depth_test_get();old_blend=gpu.state.blend_get()
        gpu.state.depth_test_set('NONE');gpu.state.blend_set('ALPHA')
        try:
            shader.bind();shader.uniform_float('viewportSize',gpu.state.viewport_get()[2:])
            shader.uniform_float('lineWidth',1.5);shader.uniform_float('color',(.4,.9,1,1))
            batch_for_shader(shader,'LINE_STRIP',{'pos':points}).draw(shader)
        finally:gpu.state.depth_test_set(old_depth);gpu.state.blend_set(old_blend)

    def cleanup(self,restore=True):
        from .actions import SESSIONS
        if restore:
            for vertex,co in zip(self.obj.data.vertices,self.initial):vertex.co=co
            self.obj.data.update()
            self.obj['contour_deformed']=self.was_deformed
            from .connectors import attach_pin_centers
            attach_pin_centers(bpy.context,self.item)
        if getattr(self,'handler',None):
            bpy.types.SpaceView3D.draw_handler_remove(self.handler,'WINDOW');self.handler=None
        if getattr(self,'timer',None):
            bpy.context.window_manager.event_timer_remove(self.timer);self.timer=None
        self.area.header_text_set(None);self.area.tag_redraw();SESSIONS.discard(self)

    def cancel(self,context):self.cleanup()

    def modal(self,context,event):
        command=self.command;self.command=None
        if command=='CANCEL' or (event.type in {'ESC','RIGHTMOUSE'} and event.value=='PRESS'):
            self.cleanup();return {'CANCELLED'}
        if command=='FINISH' or (event.type in {'RET','NUMPAD_ENTER','TAB'} and event.value=='PRESS'):
            self.cleanup(restore=False);return {'FINISHED'}
        if event.type=='TIMER':return {'RUNNING_MODAL'}
        mouse=Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y))
        ui=next((r for r in self.area.regions if r.type=='UI' and r.width>1),None)
        if self.stroke is None and ui and ui.x<=event.mouse_x<ui.x+ui.width:return {'PASS_THROUGH'}
        if event.type=='Z' and event.ctrl and event.value=='PRESS':
            if self.history:
                for vertex,co in zip(self.obj.data.vertices,self.history.pop()):vertex.co=co
                self.obj.data.update()
                from .connectors import attach_pin_centers
                attach_pin_centers(context,self.item)
            return {'RUNNING_MODAL'}
        if event.type in {'WHEELUPMOUSE','WHEELDOWNMOUSE'}:
            self.radius=max(12,min(350,self.radius*(1.15 if event.type=='WHEELUPMOUSE' else 1/1.15)))
            self.area.tag_redraw();return {'RUNNING_MODAL'}
        if event.type=='LEFTMOUSE' and event.value=='PRESS':
            matrix=world_matrix(self.obj)
            mesh=geo.snapshot(self.obj,context.evaluated_depsgraph_get())
            try:tree=geo.mesh_bvh(mesh)
            finally:bpy.data.meshes.remove(mesh)
            origin=view3d_utils.region_2d_to_origin_3d(self.region,self.rv3d,mouse)
            direction=view3d_utils.region_2d_to_vector_3d(self.region,self.rv3d,mouse)
            hit=tree.ray_cast(origin,direction)[0]
            if hit is not None:
                world=[matrix@v.co for v in self.obj.data.vertices]
                center=sum(world[:self.count],Vector())/self.count
                normal=sum(((a-center).cross(b-center) for a,b in zip(world[:self.count],world[1:self.count]+world[:1])),Vector()).normalized()
                if normal.dot(direction)>0:normal=-normal
                side=view3d_utils.region_2d_to_location_3d(self.region,self.rv3d,mouse+Vector((self.radius,0)),hit)
                radius=max((side-hit).length,1e-8)
                weights=[max(0,1-((p-hit).length/radius)**2)**2 for p in world]
                original=[v.co.copy() for v in self.obj.data.vertices];self.history.append(original)
                limits=[]
                for point in world:
                    distances=[self.source_tree.ray_cast(point+normal*self.epsilon*s,normal*s)[3] for s in (-1,1)]
                    if any(d is None for d in distances):limits.append((0.,0.));continue
                    margin=max(self.epsilon*10,min(distances)*.03)
                    limits.append((-max(0,distances[0]-margin),max(0,distances[1]-margin)))
                self.stroke=(original,weights,matrix.inverted().to_3x3()@normal,mouse.y,radius/self.radius,event.shift,limits)
            return {'RUNNING_MODAL'}
        if event.type=='MOUSEMOVE':
            self.cursor=mouse
            if self.stroke:
                original,weights,normal,start,scale,smoothing,limits=self.stroke
                delta=(mouse.y-start)*(.025 if smoothing else scale)
                displace(self.obj.data,self.count,original,weights,normal,delta,smoothing)
                clamp_stroke(self.obj.data,self.count,original,normal,limits)
                self.obj['contour_deformed']=True
                from .connectors import attach_pin_centers
                attach_pin_centers(context,self.item)
            self.area.tag_redraw();return {'RUNNING_MODAL'}
        if event.type=='LEFTMOUSE' and event.value=='RELEASE':self.stroke=None;return {'RUNNING_MODAL'}
        if event.type in {'MIDDLEMOUSE','NDOF_MOTION'}:return {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}
