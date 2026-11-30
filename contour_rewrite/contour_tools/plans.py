# SPDX-License-Identifier: GPL-3.0-or-later
"""Store each source's cut plan separately, including its non-destructive inputs."""
import uuid
import bpy
from . import data


def copy_group(source,target):
    """Copy saved RNA values and ID references without rebuilding any geometry."""
    for prop in source.bl_rna.properties:
        key=prop.identifier
        if key=='rna_type':continue
        if prop.type=='COLLECTION':
            collection=getattr(target,key);collection.clear()
            for item in getattr(source,key):copy_group(item,collection.add())
        elif not prop.is_readonly and source.is_property_set(key):
            value=getattr(source,key)
            setattr(target,key,tuple(value) if getattr(prop,'is_array',False) else value)


def copy_outlines(source,target):
    target.clear()
    for item in source:copy_group(item,target.add())


def plan_records(settings):
    records=[(p.source,p.owner_id) for p in settings.saved_plans if p.source and p.owner_id]
    if settings.source and settings.owner_id:records.append((settings.source,settings.owner_id))
    return records


def hide_branch(settings,token):
    """Hide previews/results of this plan and any plans cut from its pieces."""
    owners={token};records=plan_records(settings)
    while True:
        children={owner for source,owner in records if source.get('contour_owner') in owners}
        if children.issubset(owners):break
        owners.update(children)
    for obj in bpy.data.objects:
        if obj.get('contour_owner') in owners and obj.get('contour_role') in {'RESULT','HELPER'}:obj.hide_set(True)


def source_changed(settings,context):
    target=settings.source
    previous=settings.plan_source or next((i.source for i in settings.outlines if i.source),None)
    if target==previous:
        settings.plan_source=target;return
    data.PLAN_LOADING=True
    try:
        for i in reversed(range(len(settings.saved_plans))):
            if not settings.saved_plans[i].source:settings.saved_plans.remove(i)
        if previous:
            saved=next((p for p in settings.saved_plans if p.source==previous),None)
            if saved is None:saved=settings.saved_plans.add();saved.source=previous
            saved.owner_id=settings.owner_id
            saved.active,saved.mode=settings.active,settings.mode
            saved.gap_mm,saved.size_basis=settings.gap_mm,settings.size_basis
            copy_outlines(settings.outlines,saved.outlines)
            for obj in bpy.data.objects:
                if obj.get('contour_owner')==settings.owner_id and obj.get('contour_role')=='HELPER':obj.hide_set(True)
        saved=next((p for p in settings.saved_plans if p.source==target),None) if target else None
        settings.outlines.clear();settings.active=-1
        settings.owner_id=(saved.owner_id if saved and saved.owner_id else uuid.uuid4().hex) if target else ''
        settings.plan_source=target
        if saved:
            copy_outlines(saved.outlines,settings.outlines)
            settings.active=saved.active
            settings.mode=saved.mode
            settings.gap_mm,settings.size_basis=saved.gap_mm,saved.size_basis
            hide_branch(settings,settings.owner_id)
            if target.get('contour_role')=='SOURCE':hide_branch(settings,target.get('contour_owner'))
            for item in settings.outlines:
                for obj in (item.helper,item.surface,item.pocket_marker,item.diagnostic):
                    if obj:obj.hide_set(False)
                for pin in item.pins:
                    if pin.preview:pin.preview.hide_set(item.kind=='GROOVE' or not pin.enabled)
        if target:
            target.hide_set(False)
            settings.status=('План восстановлен: ' if saved else 'Новый план для детали: ')+target.name
        else:settings.status='Выберите модель или готовую деталь'
    finally:data.PLAN_LOADING=False


def protected_inputs(settings):
    """A parent rebuild must not delete geometry used by another cut plan."""
    return {source for source,_ in plan_records(settings)}
