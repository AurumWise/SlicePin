"""Install the finished archive into a disposable local extension repository."""
import addon_utils
import importlib
import json
from pathlib import Path
import tempfile
import zipfile
import bpy

ROOT=Path(__file__).resolve().parents[1]
archive=ROOT.parent/'SlicePin-0.8.4-alpha.zip'
qa_root=(ROOT/'test_results').resolve()
with tempfile.TemporaryDirectory(prefix='contour_qa_',dir=qa_root) as temp:
    repo_dir=Path(temp).resolve()
    assert qa_root in repo_dir.parents
    package=repo_dir/'contour_tools'
    package.mkdir()
    with zipfile.ZipFile(archive) as z:
        names=z.namelist()
        assert not any('__pycache__' in name or name.endswith('.pyc') for name in names)
        assert all(not Path(name).is_absolute() and '..' not in Path(name).parts for name in names)
        z.extractall(package)
    result=bpy.ops.preferences.extension_repo_add(name='Contour QA',use_custom_directory=True,custom_directory=str(repo_dir),type='LOCAL')
    assert result=={'FINISHED'},result
    repo=next(r for r in bpy.context.preferences.extensions.repos if Path(r.directory).resolve()==repo_dir)
    name=f'bl_ext.{repo.module}.contour_tools'
    bpy.ops.preferences.addon_enable(module=name)
    module=importlib.import_module(name)
    assert Path(module.__file__).resolve().parent==package
    assert module.bl_info['version']==(0,8,4) and module.bl_info['name']=='SlicePin'
    assert hasattr(bpy.context.scene,'contour_settings')
    assert hasattr(bpy.types,'CT_PT_main')
    community=importlib.import_module(name+'.community')
    assert all(service in community._previews for service in ('YOUTUBE','BOOSTY'))
    for service in ('YOUTUBE','BOOSTY'):
        icon_image=bpy.data.images.load(str(package/'icons'/(service.lower()+'.png')),check_existing=False)
        try:assert min(icon_image.size)>0
        finally:bpy.data.images.remove(icon_image)
    if not bpy.app.background:assert all(community.icon_id(service)>0 for service in ('YOUTUBE','BOOSTY'))
    settings=bpy.context.scene.contour_settings
    bpy.context.scene.unit_settings.system='NONE'
    assert settings.mode=='PLANE' and settings.curve_input=='STROKE'
    assert settings.connector_enabled and settings.size_basis=='MODEL_MM'
    settings.connector_shape='CHAMFER_BOX'
    import bmesh
    from mathutils import Vector
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
    mesh=bpy.data.meshes.new('installed QA');bm.to_mesh(mesh);bm.free()
    obj=bpy.data.objects.new('installed QA',mesh);bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.update();settings.source=obj
    preview=importlib.import_module(name+'.previews')
    workflow=importlib.import_module(name+'.workflow')
    geometry=importlib.import_module(name+'.geometry')
    preview.create_projected(bpy.context,settings,[Vector((-15,0,0)),Vector((15,0,0))],
                             Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    # Recut a real installed result without reusing its parent's outlines.
    child,sibling=parts;parent_token=settings.owner_id;parent_uid=settings.outlines[0].uid
    connectors=importlib.import_module(name+'.connectors')
    sibling_shape=connectors.fingerprint(sibling.data)
    for selected in bpy.context.selected_objects:selected.select_set(False)
    child.select_set(True);bpy.context.view_layer.objects.active=child
    assert bpy.ops.contour.use_active()=={'FINISHED'}
    assert settings.source==child and settings.owner_id!=parent_token and not settings.outlines
    settings.connector_enabled=False
    preview.create_projected(bpy.context,settings,[Vector((0,-15,0)),Vector((0,15,0))],
                             Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    recut_parts=workflow.build(bpy.context,settings)
    assert len(recut_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in recut_parts)
    assert not sibling.hide_get() and connectors.fingerprint(sibling.data)==sibling_shape
    settings.source=obj
    assert settings.owner_id==parent_token and settings.outlines[0].uid==parent_uid
    assert all(p.hide_get() for p in recut_parts)
    settings.cut_mode='POLYGONS'
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    settings.outlines[0].enabled=False;settings.mode='CURVE';settings.active=-1;settings.connector_enabled=False
    preview.create_projected(bpy.context,settings,[Vector(p) for p in [(-15,-1,0),(-5,1,0),(5,-1,0),(15,1,0)]],
                             Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    enum=bpy.types.UILayout.bl_rna.functions['label'].parameters['icon'].enum_items.keys()
    icons={'MESH_PLANE','CURVE_PATH','MOD_SOLIDIFY','HIDE_ON','HIDE_OFF','EYEDROPPER',
           'CURVE_BEZCURVE','GREASEPENCIL','ADD','REMOVE','EDITMODE_HLT','MOD_BOOLEAN',
           'COMMUNITY','URL','EXPORT','TRIA_LEFT','TRIA_RIGHT','RESTRICT_SELECT_OFF','PIVOT_MEDIAN','CHECKMARK','CANCEL',
           'DRIVER_ROTATIONAL_DIFFERENCE','SCULPTMODE_HLT','SNAP_FACE_CENTER','LOOP_BACK','OUTLINER_OB_MESH'}
    assert icons.issubset(set(enum)),icons-set(enum)
    for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
    settings.outlines.clear();settings.owner_id='';settings.mode='GROOVE'
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
    mesh=bpy.data.meshes.new('installed pocket QA');bm.to_mesh(mesh);bm.free()
    obj=bpy.data.objects.new('installed pocket QA',mesh);bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.objects.active=obj;bpy.context.view_layer.update();settings.source=obj
    actions=importlib.import_module(name+'.actions')
    item=actions.add_outline(bpy.context,settings,[Vector(p) for p in [(-4,-4,10),(4,-4,10),(4,4,10),(-4,4,10)]])
    settings.cut_mode='LINE'
    picking=importlib.import_module(name+'.picking')
    picking.set_region(bpy.context,item,Vector((0,0,10)))
    assert item.pocket_seed_set and item.pocket_marker
    assert item.surface and item.surface.get('contour_pocket_bottom')
    item.depth_mm=3
    assert not item.surface_error
    assert all(abs(v.co.z-6.85)<1e-4 for v in item.surface.data.vertices)
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and sum(bool(o.get('contour_is_insert')) for o in parts)==1
    assert all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    assert item.pocket_marker.hide_get()
    settings.cut_mode='POLYGONS'
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
    settings.outlines.clear();settings.owner_id='';settings.mode='SURFACE';settings.connector_enabled=True;settings.surface_cut_mode='LINE'
    bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=4)
    mesh=bpy.data.meshes.new('installed surface QA');bm.to_mesh(mesh);bm.free()
    obj=bpy.data.objects.new('installed surface QA',mesh);bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.objects.active=obj;bpy.context.view_layer.update();settings.source=obj
    import math
    item=actions.add_outline(bpy.context,settings,[Vector((4*math.cos(i*math.tau/32),4*math.sin(i*math.tau/32),0)) for i in range(32)])
    caps=importlib.import_module(name+'.caps');deform=importlib.import_module(name+'.deform')
    surface=caps.prepare(bpy.context,item)
    assert bpy.ops.contour.contact_surface(action='SMOOTH')=={'FINISHED'}
    surface=item.surface;original=[v.co.copy() for v in surface.data.vertices]
    deform.displace(surface.data,surface['contour_boundary_count'],original,[1.]*len(original),Vector((0,0,1)),.1)
    surface['contour_deformed']=True
    parts=workflow.build(bpy.context,settings)
    assert len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    assert item.surface_cut_mode=='LINE' and len(item.pins)==1
    motion=importlib.import_module(name+'.pinmotion');connectors=importlib.import_module(name+'.connectors')
    if bpy.context.window_manager.keyconfigs.addon:
        assert len(motion.KEYMAPS)==2
        assert all(km.name=='Object Mode' for km,kmi in motion.KEYMAPS)
    motion.translate(item.pins[0],Vector((-1.1,0,0)))
    second=connectors.add_pin(bpy.context,settings,item);motion.translate(second,Vector((1.1,0,0)))
    parts=workflow.build(bpy.context,settings)
    assert len(item.pins)==2 and len(parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in parts)
    assert all(hasattr(bpy.types,p) for p in ['CT_PT_contours','CT_PT_setup','CT_PT_result'])
    feedback=importlib.import_module(name+'.feedback')
    preview_mesh=geometry.snapshot(obj,bpy.context.evaluated_depsgraph_get())
    try:
        live=feedback.LivePreview(preview_mesh)
        top=(68)**.5
        good=[Vector((x,y,top)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]]
        live.update([[good[i] for i in (0,2,3,1)]])
        assert live.error and live.red and live.edges and not live.checked
        # The coarse sphere can put the provisional analytic quad outside
        # individual skin facets. Such draft triangles are now hidden until
        # the exact projected seam is checked; the final blue state must pass.
        live.update([good]);assert not live.checked
        live.validate(force=True);assert live.checked and not live.error and not live.red
        live.enable_async();assert live.worker is not None
        live.update([[good[i] for i in (0,2,3,1)]])
        import time
        deadline=time.monotonic()+20
        while live.pending and time.monotonic()<deadline:
            live.validate(immediate=True);time.sleep(.025)
        assert not live.pending and not live.async_failed and live.error and live.red
        live.update([good])
        deadline=time.monotonic()+20
        while live.pending and time.monotonic()<deadline:
            live.validate(immediate=True);time.sleep(.025)
        assert live.checked and not live.error
    finally:
        live.close();bpy.data.meshes.remove(preview_mesh)
    # Check the spatial fallback and worker from the installed archive.
    import sys
    sys.path.insert(0,str(ROOT/'tests'))
    from curved_fixture import curved_tube
    spatial,loop=curved_tube()
    spatial_live=feedback.LivePreview(spatial)
    try:
        spatial_live.enable_async();spatial_live.update([loop])
        deadline=time.monotonic()+20
        while spatial_live.pending and time.monotonic()<deadline:
            spatial_live.validate(immediate=True);time.sleep(.025)
        assert spatial_live.checked and not spatial_live.error,spatial_live.error
        pieces,_=geometry.surface_split(spatial,[loop])
        try:assert len(pieces)==2 and all(geometry.mesh_metrics(p)['nonmanifold']==0 for p in pieces)
        finally:
            for p in pieces:bpy.data.meshes.remove(p)
    finally:
        spatial_live.close();bpy.data.meshes.remove(spatial)
    export_collection=bpy.data.collections.new('Installed ZIP collection')
    bpy.context.scene.collection.children.link(export_collection)
    nested=bpy.data.collections.new('Installed ZIP nested')
    export_collection.children.link(nested)
    for i in range(2):
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=2)
        data=bpy.data.meshes.new('Installed export mesh');bm.to_mesh(data);bm.free()
        part=bpy.data.objects.new('Installed export '+str(i),data)
        (nested if i else export_collection).objects.link(part)
        if i:part.hide_viewport=True
    bpy.context.view_layer.layer_collection.children[export_collection.name].children[nested.name].exclude=True
    settings.export_collection=export_collection;settings.export_format='STL'
    with tempfile.TemporaryDirectory(prefix='export_',dir=qa_root) as export_dir:
        assert bpy.ops.contour.export_parts(directory=export_dir)=={'FINISHED'}
        assert len(list(Path(export_dir).glob('*.stl')))==2
    assert community.COMMUNITY_LINKS['YOUTUBE'][2]=='Связь с автором'
    assert community.COMMUNITY_LINKS['BOOSTY'][2]=='Обновления и связь с автором'
    from finite_curve_fixture import letter_sha
    sha=bpy.data.objects.new('Installed finite curve QA',letter_sha())
    bpy.context.scene.collection.objects.link(sha)
    settings.source=sha;settings.mode='CURVE';settings.cut_mode='LINE';settings.connector_enabled=False
    bpy.context.view_layer.update()
    operation=preview.create_projected(bpy.context,settings,[Vector((-3,0,0)),Vector((0,1,0)),Vector((3,0,0))],
        Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    finite_parts=workflow.build(bpy.context,settings)
    assert len(finite_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in finite_parts)
    small=min(finite_parts,key=lambda o:geometry.mesh_metrics(o.data)['volume'])
    assert min(v.co.x for v in small.data.vertices)>=-1.5001 and max(v.co.x for v in small.data.vertices)<=1.5001
    settings.cut_mode='POLYGONS'
    curved_polygon_parts=workflow.build(bpy.context,settings)
    assert len(curved_polygon_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in curved_polygon_parts)
    curved_small=min(curved_polygon_parts,key=lambda o:geometry.mesh_metrics(o.data)['volume'])
    assert min(v.co.x for v in curved_small.data.vertices)>=-1.5001 and max(v.co.x for v in curved_small.data.vertices)<=1.5001
    # The installed drawn plane shares the same finite endpoint constraints.
    bm=bmesh.new();bm.from_mesh(sha.data)
    for i in range(8):
        loose=bmesh.ops.create_cube(bm,size=.3)['verts']
        for vertex in loose:vertex.co+=Vector((30+i,0,0))
    bm.to_mesh(sha.data);bm.free();bpy.context.view_layer.update()
    for existing in settings.outlines:existing.enabled=False
    settings.mode='PLANE';settings.active=-1;settings.gap_mm=.2;settings.cut_mode='LINE'
    preview.create_projected(bpy.context,settings,[Vector((-3,0,0)),Vector((3,0,0))],
        Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    plane_parts=workflow.build(bpy.context,settings)
    assert len(plane_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in plane_parts)
    small=min(plane_parts,key=lambda o:geometry.mesh_metrics(o.data)['volume'])
    assert min(v.co.x for v in small.data.vertices)>=-1.5001 and max(v.co.x for v in small.data.vertices)<=1.5001
    assert abs(geometry.mesh_metrics(sha.data)['volume']-sum(geometry.mesh_metrics(o.data)['volume'] for o in plane_parts)-2.4)<.001
    settings.gap_mm=0
    settings.cut_mode='POLYGONS'
    finite_parts=workflow.build(bpy.context,settings)
    assert len(finite_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in finite_parts)
    small=min(finite_parts,key=lambda o:geometry.mesh_metrics(o.data)['volume'])
    assert min(v.co.x for v in small.data.vertices)>=-1.5001 and max(v.co.x for v in small.data.vertices)<=1.5001
    # Exact opposing duplicate faces on an old cut input must be cancelled
    # on the disposable skin, retaining the original datablock unchanged.
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=20);bm.verts.index_update()
    coords=[tuple(v.co) for v in bm.verts];faces=[tuple(v.index for v in f.verts) for f in bm.faces];bm.free()
    n=len(coords);coords.append((-14,-12,0));faces.extend(((0,1,n),(n,1,0)))
    data=bpy.data.meshes.new('Installed duplicate-face source');data.from_pydata(coords,[],faces);data.update()
    duplicate_source=bpy.data.objects.new('Installed duplicate-face source',data)
    bpy.context.scene.collection.objects.link(duplicate_source)
    settings.source=duplicate_source;settings.mode='CURVE';settings.cut_mode='LINE';settings.connector_enabled=False
    bpy.context.view_layer.update();before_duplicate=connectors.fingerprint(data,topology=True)
    preview.create_projected(bpy.context,settings,[Vector((-15,0,0)),Vector((0,1,0)),Vector((15,0,0))],
        Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    duplicate_parts=workflow.build(bpy.context,settings)
    assert len(duplicate_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in duplicate_parts)
    assert abs(sum(geometry.mesh_metrics(o.data)['volume'] for o in duplicate_parts)-8000)<.001
    assert before_duplicate==connectors.fingerprint(data,topology=True)
    assert not workflow.boolean_volume_valid('DIFFERENCE',32000,11,.000002)
    # Physical millimetres on a metre-based scene, including a legacy pin.
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=.2)
    data=bpy.data.meshes.new('Installed metric model');bm.to_mesh(data);bm.free()
    metric=bpy.data.objects.new('Installed metric model',data);bpy.context.scene.collection.objects.link(metric)
    settings.source=metric;settings.mode='PLANE';settings.cut_mode='LINE';settings.gap_mm=0
    settings.connector_enabled=True;settings.connector_auto_size=True;settings.connector_shape='CYLINDER'
    bpy.context.view_layer.update()
    operation=preview.create_projected(bpy.context,settings,[Vector((-.15,0,0)),Vector((.15,0,0))],
        Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,.4)))
    pin=operation.pins[0];old_width=pin.width_mm;old_shape=connectors.fingerprint(pin.preview.data)
    pin.property_unset('unit_scale_hint');bpy.context.scene.unit_settings.system='METRIC'
    connectors.sync_scene_units(bpy.context.scene)
    assert abs(pin.width_mm-old_width*1000)<.001
    assert connectors.fingerprint(pin.preview.data)==old_shape
    installed_data=importlib.import_module(name+'.data')
    assert abs(installed_data.millimeters(bpy.context.scene,.15)-.00015)<1e-10
    metric_parts=workflow.build(bpy.context,settings)
    assert len(metric_parts)==2 and all(geometry.mesh_metrics(o.data)['nonmanifold']==0 for o in metric_parts)
    assert abs(sum(geometry.mesh_metrics(o.data)['volume'] for o in metric_parts)-.008)<.000008
    report={'blender':bpy.app.version_string,'archive':archive.name,'entries':names,
            'module':name,'registered':True,'native_icons_valid':True,'bytecode_excluded':True,
            'installed_plane_and_pin':True,'installed_pocket_and_insert':True,'installed_region_selection':True,
            'installed_editable_surface':True,'installed_line_cut_and_pin':True,'installed_polygon_plane_and_curve':True,
            'installed_both_pocket_styles':True,'four_stage_panels':True,'shared_cut_selector':True,'hand_stroke_default':True}
    report['installed_spatial_cap_and_worker']=True
    report['installed_recursive_hidden_collection_export']=True
    report['installed_finite_curve_middle_stem_only']=True
    report['installed_finite_plane_middle_stem_and_gap']=True
    report['installed_uncut_islands_kept_in_body']=True
    report['installed_metric_mm_and_legacy_pin_migration']=True
    report['installed_duplicate_face_recut']=True
    report['boolean_volume_guard']=True
    report['installed_two_pins']=True;report['pin_hold_keymaps']=True
    report['service_icons_loaded']=True
    report['installed_live_fill_and_repair']=True;report['localized_error_polygons']=True
    report['installed_async_seam_check']=True
    report['installed_result_recut']=True;report['sibling_preserved']=True;report['parent_plan_restored']=True
    report['author_links']={key:value[1] for key,value in community.COMMUNITY_LINKS.items()}
    bpy.ops.preferences.addon_disable(module=name)
    assert preview.sync_units_on_load not in bpy.app.handlers.load_post
    assert not motion.KEYMAPS
    assert community._previews is None
    assert not hasattr(bpy.context.scene,'contour_settings')
    (ROOT/'test_results'/'installation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False),flush=True)

