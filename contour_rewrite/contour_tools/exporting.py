# SPDX-License-Identifier: GPL-3.0-or-later
"""Export a collection through visible temporary copies, leaving originals alone."""
import os
import bpy
from .data import export_scale


def models(collection):
    return sorted((obj for obj in collection.all_objects if obj.type=='MESH'),
                  key=lambda obj:obj.name) if collection else []


def write(context, objects, paths, file_format):
    selected=list(context.selected_objects)
    active=context.view_layer.objects.active
    temporary=bpy.data.collections.new('SlicePin export temporary')
    context.scene.collection.children.link(temporary)
    copies=[];created=[]
    try:
        for obj in selected:obj.select_set(False)
        context.view_layer.update()
        for original,path in zip(objects,paths):
            world=original.matrix_world.copy()
            obj=original.copy();copies.append(obj)
            temporary.objects.link(obj)
            obj.animation_data_clear();obj.constraints.clear()
            obj.parent=None;obj.matrix_world=world
            obj.hide_viewport=False;obj.hide_render=False;obj.hide_select=False
            obj.hide_set(False);obj.select_set(True)
            context.view_layer.objects.active=obj
            context.view_layer.update()
            created.append(path)
            if file_format=='STL':
                status=bpy.ops.wm.stl_export(filepath=path,export_selected_objects=True,
                    apply_modifiers=True,global_scale=export_scale(context.scene))
            else:
                status=bpy.ops.wm.obj_export(filepath=path,export_selected_objects=True,
                    apply_modifiers=True,export_materials=False,global_scale=export_scale(context.scene))
            if status!={'FINISHED'}:raise RuntimeError('Экспорт не завершён: '+original.name)
            obj.select_set(False)
            copies.remove(obj);bpy.data.objects.remove(obj,do_unlink=True)
    except Exception:
        for path in created:
            if os.path.isfile(path):os.remove(path)
        raise
    finally:
        for obj in copies:bpy.data.objects.remove(obj,do_unlink=True)
        bpy.data.collections.remove(temporary)
        for obj in selected:obj.select_set(True)
        context.view_layer.objects.active=active
