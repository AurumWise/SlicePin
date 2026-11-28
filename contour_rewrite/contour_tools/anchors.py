# SPDX-License-Identifier: GPL-3.0-or-later
"""Surface-only binding; open camera strokes deliberately remain unconstrained."""
import bpy
from mathutils import Vector
from . import geometry as geo
from .projections import world_matrix

EDITING=None


def wrapper(item):
    if item.kind not in {'SURFACE','GROOVE'} or not item.helper or not item.source:return
    modifier=next((m for m in item.helper.modifiers if m.type=='SHRINKWRAP'),None)
    if modifier is None:modifier=item.helper.modifiers.new('Контур · на поверхности','SHRINKWRAP')
    modifier.target=item.source
    modifier.wrap_method='NEAREST_SURFACEPOINT'
    modifier.offset=0
    modifier.show_in_editmode=True
    modifier.show_on_cage=True


def project(item,points,context):
    mesh=geo.snapshot(item.source,context.evaluated_depsgraph_get())
    try:
        tree=geo.mesh_bvh(mesh)
        return [tree.find_nearest(p)[0] for p in points]
    finally:bpy.data.meshes.remove(mesh)


def bind(item,context):
    if item.kind not in {'SURFACE','GROOVE'} or not item.helper:return
    helper=item.helper
    matrix=world_matrix(helper);inverse=matrix.inverted()
    spline=helper.data.splines[0];spline.use_cyclic_u=True
    controls=list(spline.bezier_points if spline.type=='BEZIER' else spline.points)
    positions=[matrix@Vector(p.co[:3]) for p in controls]
    for control,hit in zip(controls,project(item,positions,context)):
        local=inverse@hit
        if spline.type=='BEZIER':
            delta=local-control.co
            control.co=local;control.handle_left+=delta;control.handle_right+=delta
        else:control.co=(*local,1)
    wrapper(item)


def begin(context,item):
    global EDITING
    # Blender's own Tab exits normally; the timer then commits the bound cage.
    EDITING=(context.scene,item.uid)


def finish(context):
    global EDITING
    if context.object and context.object.mode!='OBJECT':
        context.object.update_from_editmode()
        bpy.ops.object.mode_set(mode='OBJECT')
    if EDITING:
        scene,uid=EDITING
        EDITING=None
        item=next((i for i in scene.contour_settings.outlines if i.uid==uid),None)
        if item:
            bind(item,context)
            scene.contour_settings.status=item.name+': редактирование завершено'


def tick(context):
    if EDITING:
        scene,uid=EDITING
        item=next((i for i in scene.contour_settings.outlines if i.uid==uid),None)
        if not item or not item.helper or item.helper.mode=='OBJECT':finish(context)
