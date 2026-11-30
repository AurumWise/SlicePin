# SPDX-License-Identifier: GPL-3.0-or-later
"""Persistent local-normal bottom and a cheap, reversible depth gesture."""
import bpy
from bpy.types import Operator,GizmoGroup
from bpy.props import StringProperty
from bpy_extras import view3d_utils
from mathutils import Matrix,Vector
from . import geometry as geo,pockets
from .data import active_outline,millimeters,effective_cut_mode
from .projections import world_matrix


def attribute(mesh,name,kind,values):
    data=mesh.attributes.new(name,kind,'POINT').data
    key='vector' if kind=='FLOAT_VECTOR' else 'value'
    data.foreach_set(key,[c for v in values for c in v] if kind=='FLOAT_VECTOR' else values)


def unit_matches(item,scene):
    return bool(item.surface and abs(item.surface.get('contour_pocket_mm_scale',1.)-millimeters(scene,1.))<1e-9)


def prepare(context,item):
    """Route once. Stored rest positions make depth edits independent of source size."""
    from .workflow import outlines_world
    from .actions import helpers_collection,tag_helper
    from .feedback import clear
    from . import progress
    progress.report(5,'Подготовка сетки паза')
    source=geo.snapshot(item.source,context.evaluated_depsgraph_get());bm=None
    try:
        with progress.span(10,51):
            bm,routes,groups=geo.surface_graph(source,[outlines_world(item)],modes=[effective_cut_mode(item)])
        matrix=world_matrix(item.source);inverse=matrix.inverted()
        seed=matrix@Vector(item.pocket_seed) if item.pocket_seed_set else None
        group,boundary=pockets.region_group(bm,routes,groups,seed)
        points,normals,faces,edges,displacements=pockets.patch_data(bm,group,boundary)
        tree=geo.mesh_bvh(source);epsilon=geo.extent(source)*1e-6
        average=sum(normals,Vector()).normalized()
        wrapped=average.length<.5 or min(n.dot(average) for n in normals)<.2
        # The actual cavity is wider than the insert by the selected clearance.
        expanded=points if wrapped else pockets.expand_boundary(points,normals,displacements,tree,millimeters(context.scene,item.clearance_mm))
        progress.report(62,'Измерение толщины стенки')
        limits=pockets.wall_limits(tree,expanded,normals,epsilon)
        progress.report(86,'Формирование дна паза')
        mesh=bpy.data.meshes.new(item.name+' · дно паза')
        mesh.from_pydata([inverse@p for p in expanded],[],faces)
        attribute(mesh,'pocket_rest','FLOAT_VECTOR',[inverse@p for p in expanded])
        attribute(mesh,'pocket_normal','FLOAT_VECTOR',[inverse.to_3x3()@n for n in normals])
        attribute(mesh,'pocket_wall','FLOAT',limits)
        rim={j for edge in edges for j in edge}
        attribute(mesh,'pocket_rim','BOOLEAN',[i in rim for i in range(len(points))])
        if item.surface:
            obj=item.surface;old=obj.data;obj.data=mesh
            if not old.users:bpy.data.meshes.remove(old)
        else:
            obj=bpy.data.objects.new(item.name+' · дно паза',mesh)
            helpers_collection(context,context.scene.contour_settings).objects.link(obj)
            tag_helper(obj,context.scene.contour_settings);item.surface=obj
        obj.parent=item.source;obj.matrix_parent_inverse=Matrix.Identity(4);obj.matrix_basis=Matrix.Identity(4)
        obj['contour_pocket_bottom']=True
        obj['contour_pocket_mm_scale']=millimeters(context.scene,1.)
        obj['contour_pocket_invalid']=False
        obj['contour_pocket_clearance']=item.clearance_mm
        obj['contour_pocket_matrix']=[v for row in matrix for v in row]
        obj['contour_pocket_wrapped']=wrapped
        # Only the transparent overlay is drawn; this data never enters export.
        obj.hide_set(True);obj.hide_select=True
        clear(item);item.surface_error=''
        update(context,item)
        return obj
    finally:
        if bm is not None:bm.free()
        bpy.data.meshes.remove(source)


def update(context,item):
    obj=item.surface
    if not obj or not obj.get('contour_pocket_bottom'):return
    mesh=obj.data
    rest=mesh.attributes['pocket_rest'].data
    normals=mesh.attributes['pocket_normal'].data
    limits=mesh.attributes['pocket_wall'].data
    depth=millimeters(context.scene,item.depth_mm)
    gap=millimeters(context.scene,item.bottom_gap_mm)
    floor=millimeters(context.scene,item.floor_mm)
    for i,v in enumerate(mesh.vertices):v.co=rest[i].vector-normals[i].vector*(depth+gap)
    invalid=[i for i,x in enumerate(limits) if x.value<depth+gap+floor]
    obj['contour_pocket_bad']=invalid
    item.surface_error=('Дно паза выходит сквозь стенку: уменьшите глубину или остаток стенки' if invalid else '')
    mesh.update()
    if context.area:context.area.tag_redraw()


def changed(item,context,reroute=False):
    if not item.helper:return
    if not item.surface or not item.surface.get('contour_pocket_bottom'):return
    reroute=reroute or not unit_matches(item,context.scene)
    if reroute:
        try:prepare(context,item)
        except (ValueError,RuntimeError) as error:
            item.surface_error=str(error)
            if item.surface:item.surface['contour_pocket_invalid']=True
            from .feedback import mark
            mark(context,item,error)
    elif not item.surface.get('contour_pocket_invalid'):update(context,item)


def frame(item):
    """Use a real sample near the patch centroid, even for a wrapping region."""
    obj=item.surface;mesh=obj.data;matrix=world_matrix(obj)
    rest=mesh.attributes['pocket_rest'].data;normals=mesh.attributes['pocket_normal'].data
    center=sum((x.vector for x in rest),Vector())/len(rest)
    i=min(range(len(rest)),key=lambda i:(rest[i].vector-center).length_squared)
    return matrix@rest[i].vector,(matrix.to_3x3()@normals[i].vector).normalized(),matrix@mesh.vertices[i].co


def draw(item):
    from .feedback import draw_geometry,triangles
    obj=item.surface
    if (not item.show_pocket_bottom or not obj or not obj.get('contour_pocket_bottom') or obj.get('contour_pocket_invalid') or not unit_matches(item,bpy.context.scene)
        or not item.helper or item.helper.hide_get() or item.source.hide_get()):return
    matrix=world_matrix(obj);mesh=obj.data;bad=set(obj.get('contour_pocket_bad',[]))
    points=[matrix@v.co for v in mesh.vertices]
    good=[];red=[]
    for face in mesh.polygons:
        (red if bad.intersection(face.vertices) else good).append([points[i] for i in face.vertices])
    draw_geometry(triangles(good),triangles(red),[])
    import gpu
    from gpu_extras.batch import batch_for_shader
    origin,normal,bottom=frame(item)
    length=max((origin-bottom).length, item.source.dimensions.length*.025)
    end=origin+normal*length
    shader=gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
    depth=gpu.state.depth_test_get();blend=gpu.state.blend_get()
    gpu.state.depth_test_set('NONE');gpu.state.blend_set('ALPHA')
    try:
        shader.bind();shader.uniform_float('viewportSize',gpu.state.viewport_get()[2:])
        shader.uniform_float('lineWidth',3.);shader.uniform_float('color',(1,.65,.08,1))
        batch_for_shader(shader,'LINES',{'pos':[bottom,end]}).draw(shader)
        shader=gpu.shader.from_builtin('UNIFORM_COLOR');shader.bind();shader.uniform_float('color',(1,.65,.08,1))
        gpu.state.point_size_set(9.)
        batch_for_shader(shader,'POINTS',{'pos':[end]}).draw(shader)
    finally:
        gpu.state.point_size_set(1.);gpu.state.depth_test_set(depth);gpu.state.blend_set(blend)


def depth_delta(context,region,rv3d,origin,normal,before,after):
    a=view3d_utils.location_3d_to_region_2d(region,rv3d,origin)
    b=view3d_utils.location_3d_to_region_2d(region,rv3d,origin+normal)
    axis=b-a if a is not None and b is not None else Vector((0,0))
    if axis.length>.5:return -(after-before).dot(axis)/axis.length_squared
    # When looking along the normal, use vertical motion at the same view scale.
    p=view3d_utils.region_2d_to_location_3d(region,rv3d,before,origin)
    q=view3d_utils.region_2d_to_location_3d(region,rv3d,before+Vector((0,1)),origin)
    return (after.y-before.y)*(q-p).length


class CT_OT_pocket_bottom(Operator):
    bl_idname,bl_label='contour.pocket_bottom','Дно паза'
    bl_options={'REGISTER','UNDO','BLOCKING'}
    bl_description='Двигайте мышь вдоль жёлтой нормали, чтобы изменить глубину по всей поверхности. Shift — точно; ЛКМ или Enter — применить; Esc — отмена'
    action:StringProperty(default='MOVE')

    @classmethod
    def poll(cls,context):
        from .actions import SESSIONS
        item=active_outline(context.scene.contour_settings)
        return context.mode=='OBJECT' and item is not None and item.kind=='GROOVE' and not SESSIONS

    def execute(self,context):
        item=active_outline(context.scene.contour_settings)
        if self.action=='TOGGLE' and item.surface:
            item.show_pocket_bottom=not item.show_pocket_bottom
            return {'FINISHED'}
        try:
            prepare(context,item);item.show_pocket_bottom=True
            item.source.hide_set(False);item.helper.hide_set(False)
            from .workflow import results
            for body in results(context.scene.contour_settings):body.hide_set(True)
            return {'FINISHED'}
        except (ValueError,RuntimeError) as error:
            item.surface_error=str(error)
            if item.surface:item.surface['contour_pocket_invalid']=True
            self.report({'ERROR'},str(error));return {'CANCELLED'}

    def invoke(self,context,event):
        if self.action not in {'MOVE','DRAG'}:return self.execute(context)
        self.item=active_outline(context.scene.contour_settings)
        stamp=[v for row in world_matrix(self.item.source) for v in row]
        if (not self.item.surface or not self.item.surface.get('contour_pocket_bottom') or self.item.surface.get('contour_pocket_invalid') or not unit_matches(self.item,context.scene) or
            list(self.item.surface.get('contour_pocket_matrix',[]))!=stamp):
            if self.execute(context)!={'FINISHED'}:return {'CANCELLED'}
        self.item.show_pocket_bottom=True;self.item.source.hide_set(False);self.item.helper.hide_set(False)
        from .workflow import results
        for body in results(context.scene.contour_settings):body.hide_set(True)
        self.area=context.area
        self.region=next(r for r in self.area.regions if r.type=='WINDOW')
        self.rv3d=context.space_data.region_3d
        self.original=self.item.depth_mm
        self.last=(Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y)) if self.action=='DRAG' else None)
        self.origin,self.normal,_=frame(self.item)
        self.pocket_depth_edit=True;self.command=None;self.closed=False
        from .actions import SESSIONS
        SESSIONS.add(self);context.window_manager.modal_handler_add(self)
        self.area.header_text_set('Глубина по местным нормалям · движение вдоль жёлтой линии · Shift: точно · ЛКМ / Enter: готово · Esc: отмена')
        self.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cleanup(self,restore=True):
        if self.closed:return
        self.closed=True
        if restore:self.item.depth_mm=self.original
        self.area.header_text_set(None);self.area.tag_redraw()
        from .actions import SESSIONS
        SESSIONS.discard(self)

    def cancel(self,context):self.cleanup()

    def modal(self,context,event):
        if self.command=='CANCEL' or event.type in {'ESC','RIGHTMOUSE'}:
            self.cleanup();return {'CANCELLED'}
        finish=(event.type in {'RET','NUMPAD_ENTER'} and event.value=='PRESS')
        finish=finish or (event.type=='LEFTMOUSE' and event.value==('RELEASE' if self.action=='DRAG' else 'PRESS'))
        if self.command=='FINISH' or finish:
            self.cleanup(False);return {'FINISHED'}
        if event.type=='MOUSEMOVE':
            current=Vector((event.mouse_x-self.region.x,event.mouse_y-self.region.y))
            if 0<=current.x<self.region.width and 0<=current.y<self.region.height:
                if self.last is not None:
                    delta=depth_delta(context,self.region,self.rv3d,self.origin,self.normal,self.last,current)
                    self.item.depth_mm=max(.01,self.item.depth_mm+delta/millimeters(context.scene,1.)*(.1 if event.shift else 1.))
                self.last=current
            else:self.last=None
            return {'RUNNING_MODAL'}
        if event.type in {'MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE'}:
            self.last=None;return {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}


class CT_GGT_pocket_bottom(GizmoGroup):
    bl_idname='CT_GGT_pocket_bottom'
    bl_label='Глубина паза'
    bl_space_type='VIEW_3D';bl_region_type='WINDOW'
    bl_options={'3D','PERSISTENT','SHOW_MODAL_ALL'}

    @classmethod
    def poll(cls,context):
        from .actions import SESSIONS
        item=active_outline(context.scene.contour_settings)
        return (not SESSIONS and context.mode=='OBJECT' and item is not None and item.enabled and
                item.kind=='GROOVE' and item.show_pocket_bottom and item.surface is not None and
                item.surface.get('contour_pocket_bottom') and not item.surface.get('contour_pocket_invalid') and unit_matches(item,context.scene) and
                not item.source.hide_get() and not item.helper.hide_get())

    def setup(self,context):
        arrow=self.gizmos.new('GIZMO_GT_arrow_3d')
        arrow.draw_style='NORMAL';arrow.color=(1,.65,.08);arrow.alpha=.85
        arrow.color_highlight=(1,.85,.35);arrow.alpha_highlight=1.
        arrow.scale_basis=.8;arrow.line_width=3.;arrow.use_draw_modal=True
        arrow.target_set_operator('contour.pocket_bottom').action='DRAG'
        self.arrow=arrow

    def draw_prepare(self,context):
        item=active_outline(context.scene.contour_settings)
        origin,normal,bottom=frame(item)
        matrix=normal.to_track_quat('Z','Y').to_matrix().to_4x4()
        matrix.translation=origin
        self.arrow.matrix_basis=matrix
