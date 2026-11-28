# SPDX-License-Identifier: GPL-3.0-or-later
"""Click a source-surface region to choose which side becomes a pocket insert."""
import bpy,bmesh
from bpy.types import Operator
from bpy.props import BoolProperty
from bpy_extras import view3d_utils
from mathutils import Matrix,Vector
from . import geometry as geo
from .data import active_outline
from .projections import world_matrix


def set_region(context,item,world_point):
    from .actions import helpers_collection,tag_helper
    item.pocket_seed=world_matrix(item.source).inverted()@world_point
    item.pocket_seed_set=True
    obj=item.pocket_marker
    if not obj:
        bm=bmesh.new()
        try:
            bmesh.ops.create_icosphere(bm,subdivisions=1,radius=max(item.source.dimensions.length*.006,1e-5))
            mesh=bpy.data.meshes.new('Контур · выбранная область');bm.to_mesh(mesh)
        finally:bm.free()
        material=bpy.data.materials.get('Контур · область паза') or bpy.data.materials.new('Контур · область паза')
        material.diffuse_color=(.25,1,.35,1);mesh.materials.append(material)
        obj=bpy.data.objects.new(item.name+' · область',mesh)
        helpers_collection(context,context.scene.contour_settings).objects.link(obj)
        tag_helper(obj,context.scene.contour_settings);item.pocket_marker=obj
        obj.parent=item.source;obj.matrix_parent_inverse=Matrix.Identity(4)
    obj.matrix_basis=world_matrix(item.source).inverted()@Matrix.Translation(world_point)
    obj.hide_set(False)
    from .feedback import prepare_item
    try:prepare_item(context,item)
    except (ValueError,RuntimeError):pass  # Keep the chosen region editable.
    context.scene.contour_settings.status='Область паза выбрана; проверьте дно и глубину'


class CT_OT_pick_region(Operator):
    bl_idname,bl_label,bl_options='contour.pick_pocket_region','Выбрать область паза',{'REGISTER','UNDO'}
    clear:BoolProperty(default=False,options={'SKIP_SAVE'})

    @classmethod
    def poll(cls,context):
        from .actions import SESSIONS
        item=active_outline(context.scene.contour_settings)
        return context.mode=='OBJECT' and item is not None and item.kind=='GROOVE' and not SESSIONS

    def invoke(self,context,event):
        if self.clear:return self.execute(context)
        from .actions import SESSIONS
        from .workflow import results
        self.item=active_outline(context.scene.contour_settings)
        self.area=context.area;self.region=next(r for r in self.area.regions if r.type=='WINDOW')
        self.rv3d=context.space_data.region_3d
        self.visibility=[(o,o.hide_get()) for o in [self.item.source]+results(context.scene.contour_settings)]
        self.visibility.append((self.item.helper,self.item.helper.hide_get()))
        if self.item.pocket_marker:self.visibility.append((self.item.pocket_marker,self.item.pocket_marker.hide_get()))
        self.item.source.hide_set(False)
        for obj in results(context.scene.contour_settings):obj.hide_set(True)
        self.item.helper.hide_set(False);context.view_layer.update()
        mesh=geo.snapshot(self.item.source,context.evaluated_depsgraph_get())
        try:self.tree=geo.mesh_bvh(mesh)
        finally:bpy.data.meshes.remove(mesh)
        self.pocket_picking=True;self.points=[];self.completed=[];self.projected=False;self.command=None
        from .capture import CT_OT_draw
        self.handler=bpy.types.SpaceView3D.draw_handler_add(CT_OT_draw.draw_nodes,(self,),'WINDOW','POST_PIXEL')
        self.timer=context.window_manager.event_timer_add(.1,window=context.window)
        self.area.header_text_set('Щёлкните по области модели, которую нужно сделать вставкой · MMB: вращать вид · Esc: отмена')
        SESSIONS.add(self);context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def execute(self,context):
        if not self.clear:return {'CANCELLED'}
        from .workflow import remove_object
        item=active_outline(context.scene.contour_settings)
        item.pocket_seed_set=False
        if item.pocket_marker:remove_object(item.pocket_marker);item.pocket_marker=None
        from .feedback import prepare_item
        try:prepare_item(context,item)
        except (ValueError,RuntimeError):pass
        return {'FINISHED'}

    def cleanup(self,restore=True):
        from .actions import SESSIONS
        if getattr(self,'handler',None):
            bpy.types.SpaceView3D.draw_handler_remove(self.handler,'WINDOW');self.handler=None
        if getattr(self,'timer',None):
            bpy.context.window_manager.event_timer_remove(self.timer);self.timer=None
        if restore:
            for obj,hidden in self.visibility:obj.hide_set(hidden)
        self.area.header_text_set(None);self.area.tag_redraw();SESSIONS.discard(self)

    def cancel(self,context):self.cleanup()

    def modal(self,context,event):
        if self.command=='CANCEL' or (event.type in {'ESC','RIGHTMOUSE'} and event.value=='PRESS'):
            self.cleanup();return {'CANCELLED'}
        if event.type=='TIMER':return {'RUNNING_MODAL'}
        ui=next((r for r in self.area.regions if r.type=='UI' and r.width>1),None)
        if ui and ui.x<=event.mouse_x<ui.x+ui.width:return {'PASS_THROUGH'}
        if event.type in {'MOUSEMOVE','LEFTMOUSE'}:
            xy=(event.mouse_x-self.region.x,event.mouse_y-self.region.y)
            origin=view3d_utils.region_2d_to_origin_3d(self.region,self.rv3d,xy)
            direction=view3d_utils.region_2d_to_vector_3d(self.region,self.rv3d,xy)
            hit=self.tree.ray_cast(origin,direction)[0]
            self.points=[hit] if hit is not None else [];self.area.tag_redraw()
            if event.type=='LEFTMOUSE' and event.value=='PRESS' and hit is not None:
                set_region(context,self.item,hit);self.cleanup(restore=False);return {'FINISHED'}
            return {'RUNNING_MODAL'}
        if event.type in {'MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE','NDOF_MOTION'}:return {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}
