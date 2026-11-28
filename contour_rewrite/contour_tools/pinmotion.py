# SPDX-License-Identifier: GPL-3.0-or-later
"""Pin-only G/R gestures: hold, move the mouse, release to commit one undo step."""
from math import atan2
import bpy
from bpy.types import Operator
from bpy.props import EnumProperty
from bpy_extras import view3d_utils
from mathutils import Matrix,Vector,Quaternion
from .projections import world_matrix

KEYMAPS=[]


def selected_pin(context):
    obj=context.active_object
    if not obj or not obj.select_get():return None
    for i,item in enumerate(context.scene.contour_settings.outlines):
        for j,pin in enumerate(item.pins):
            if pin.preview==obj and pin.enabled:return i,j,item,pin
    return None


def assign_world(obj,matrix):
    obj.matrix_basis=world_matrix(obj.parent).inverted()@matrix if obj.parent else matrix


def select_pin(context,item,pin):
    from .workflow import results
    for obj in context.selected_objects:obj.select_set(False)
    if item.source:item.source.hide_set(False)
    for obj in results(context.scene.contour_settings):obj.hide_set(True)
    if item.helper:item.helper.hide_set(False)
    if item.surface:item.surface.hide_set(False)
    for p in item.pins:
        if p.preview:p.preview.hide_set(not p.enabled)
    pin.preview.select_set(True);context.view_layer.objects.active=pin.preview


def recenter(context,item,pin):
    from .connectors import default_frame,attach_pin_centers
    matrix=world_matrix(pin.preview);matrix.translation=default_frame(item,item.source,context).translation
    assign_world(pin.preview,matrix)
    attach_pin_centers(context,item)


def anchor_motion(context,item,pin):
    if not pin.attach_to_surface:return
    from .connectors import attach_pin_centers
    obj=pin.preview;surface=item.surface
    if surface and (surface.get('contour_contact_patch') or surface.get('contour_polygon_patch')):
        attach_pin_centers(context,item);return
    matrix=world_matrix(obj);center=matrix.translation
    if item.kind=='PLANE':
        plane=world_matrix(item.helper)
        normal=(plane.to_3x3().inverted().transposed()@Vector((0,0,1))).normalized()
        matrix.translation=center-normal*(center-plane.translation).dot(normal)
        assign_world(obj,matrix)
    elif item.kind=='CURVE' and surface:
        from mathutils.bvhtree import BVHTree
        transform=world_matrix(surface)
        tree=BVHTree.FromPolygons([transform@v.co for v in surface.data.vertices],[tuple(p.vertices) for p in surface.data.polygons])
        nearest=tree.find_nearest(center)[0]
        if nearest is not None:matrix.translation=nearest;assign_world(obj,matrix)


def translate(pin,delta):
    matrix=world_matrix(pin.preview);matrix.translation+=delta;assign_world(pin.preview,matrix)


def rotate(pin,axis,angle):
    matrix=world_matrix(pin.preview)
    updated=(Quaternion(axis.normalized(),angle).to_matrix()@matrix.to_3x3()).to_4x4()
    updated.translation=matrix.translation;assign_world(pin.preview,updated)


class CT_OT_pin_hold(Operator):
    bl_idname,bl_label='contour.pin_hold','Правка шипа удержанием G / R'
    bl_description='Удерживайте G для перемещения или R для вращения, двигайте мышь; отпустите клавишу, чтобы применить. X/Y/Z — ось, Esc — отмена'
    bl_options={'REGISTER','UNDO','BLOCKING'}
    key:EnumProperty(items=[('G','G','Перемещение'),('R','R','Вращение')],options={'HIDDEN','SKIP_SAVE'})

    @classmethod
    def poll(cls,context):
        from .actions import SESSIONS
        return (context.mode=='OBJECT' and context.area is not None and context.area.type=='VIEW_3D'
                and context.region is not None and context.region.type=='WINDOW' and not SESSIONS
                and selected_pin(context) is not None)

    def invoke(self,context,event):
        from .actions import SESSIONS
        found=selected_pin(context)
        if not found:return {'CANCELLED'}
        i,j,self.item,self.pin=found
        settings=context.scene.contour_settings;settings.active=i;self.item.active_pin=j
        self.original=self.pin.preview.matrix_basis.copy();self.axis=None
        self.area=context.area;self.region=context.region;self.rv3d=context.space_data.region_3d
        self.last=Vector((event.mouse_region_x,event.mouse_region_y))
        self.pin_edit=True;self.command=None;self.closed=False
        self.timer=context.window_manager.event_timer_add(.1,window=context.window)
        SESSIONS.add(self);context.window_manager.modal_handler_add(self);self.header()
        return {'RUNNING_MODAL'}

    def header(self):
        action='Перемещение' if self.key=='G' else 'Вращение'
        axis=f' · ось {self.axis}' if self.axis else ''
        self.area.header_text_set(f'{action} шипа{axis} · держите {self.key} и двигайте мышь · отпустите {self.key}: готово · X/Y/Z: ось · Esc: отмена')
        self.area.tag_redraw()

    def step(self,context,event):
        current=Vector((event.mouse_region_x,event.mouse_region_y));delta=current-self.last
        matrix=world_matrix(self.pin.preview);pivot=matrix.translation
        fine=.1 if event.shift else 1.
        axis=Vector(tuple(1. if c==self.axis else 0. for c in 'XYZ')) if self.axis else None
        if self.key=='G':
            before=view3d_utils.region_2d_to_location_3d(self.region,self.rv3d,self.last,pivot)
            after=view3d_utils.region_2d_to_location_3d(self.region,self.rv3d,current,pivot)
            movement=after-before
            if axis is not None:
                a=view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,pivot)
                b=view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,pivot+axis)
                projected=b-a if a is not None and b is not None else Vector((0,0))
                if projected.length>.01:movement=axis*(delta.dot(projected)/projected.length_squared)
                else:
                    unit=view3d_utils.region_2d_to_location_3d(self.region,self.rv3d,self.last+Vector((0,1)),pivot)
                    movement=axis*delta.y*(unit-before).length
            translate(self.pin,movement*fine);anchor_motion(context,self.item,self.pin)
        else:
            center=view3d_utils.location_3d_to_region_2d(self.region,self.rv3d,pivot)
            a=self.last-center if center is not None else Vector((0,0))
            b=current-center if center is not None else Vector((0,0))
            if min(a.length,b.length)>16:
                angle=atan2(a.x*b.y-a.y*b.x,a.dot(b))
            else:angle=(delta.x+delta.y)*.01
            rotate(self.pin,axis if axis is not None else self.rv3d.view_rotation@Vector((0,0,1)),angle*fine)
        self.last=current;self.area.tag_redraw()

    def cleanup(self,restore=True):
        if getattr(self,'closed',False):return
        self.closed=True
        from .actions import SESSIONS
        if restore and self.pin.preview:self.pin.preview.matrix_basis=self.original
        if getattr(self,'timer',None):bpy.context.window_manager.event_timer_remove(self.timer);self.timer=None
        self.area.header_text_set(None);self.area.tag_redraw();SESSIONS.discard(self)

    def cancel(self,context):self.cleanup()

    def modal(self,context,event):
        if self.command=='CANCEL' or event.type=='WINDOW_DEACTIVATE' or (event.type in {'ESC','RIGHTMOUSE'} and event.value=='PRESS'):
            self.cleanup();return {'CANCELLED'}
        if self.command=='FINISH' or (event.type==self.key and event.value=='RELEASE'):
            self.cleanup(restore=False);return {'FINISHED'}
        if event.type in {'X','Y','Z'} and event.value=='PRESS':
            self.axis=None if self.axis==event.type else event.type;self.header();return {'RUNNING_MODAL'}
        ui=next((r for r in self.area.regions if r.type=='UI' and r.width>1),None)
        if ui and ui.x<=getattr(event,'mouse_x',-1)<ui.x+ui.width:
            if event.type=='MOUSEMOVE':self.last=Vector((event.mouse_region_x,event.mouse_region_y))
            return {'PASS_THROUGH'}
        if event.type=='MOUSEMOVE':self.step(context,event);return {'RUNNING_MODAL'}
        if event.type in {'MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE'}:return {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}


def register_keymaps():
    config=bpy.context.window_manager.keyconfigs.addon
    if not config:return
    keymap=config.keymaps.new(name='Object Mode',space_type='EMPTY')
    for key in ('G','R'):
        entry=keymap.keymap_items.new(CT_OT_pin_hold.bl_idname,key,'PRESS')
        entry.properties.key=key;KEYMAPS.append((keymap,entry))


def unregister_keymaps():
    for keymap,entry in KEYMAPS:keymap.keymap_items.remove(entry)
    KEYMAPS.clear()
