"""Physical millimetres, legacy preview migration and signed inner shells."""
import sys,json,unittest
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import data,previews,connectors,plans,workflow,geometry as geo
contour_tools.register()

class SceneUnits(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.scene=bpy.context.scene;self.scene.unit_settings.system='NONE';self.scene.unit_settings.scale_length=1
        self.s=self.scene.contour_settings;self.s.source=None;self.s.outlines.clear();self.s.saved_plans.clear()
        self.s.size_basis='MODEL_MM';self.s.mode='PLANE';self.s.surface_cut_mode='LINE';self.s.gap_mm=0
        self.s.connector_enabled=True;self.s.connector_auto_size=True;self.s.connector_shape='CYLINDER'
        self.s.connector_clearance_mm=.15
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=.2)
        mesh=bpy.data.meshes.new('metric fixture');bm.to_mesh(mesh);bm.free()
        self.obj=bpy.data.objects.new('metric fixture',mesh);self.scene.collection.objects.link(self.obj)
        self.s.source=self.obj;bpy.context.view_layer.objects.active=self.obj;bpy.context.view_layer.update()

    def legacy_pin(self):
        item=previews.create_projected(bpy.context,self.s,[Vector((-.15,0,0)),Vector((.15,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,.4)))
        item.pins[0].property_unset('unit_scale_hint')
        return item,item.pins[0]

    def test_01_none_units_keep_stl_coordinates_in_mm(self):
        self.assertEqual(data.millimeters(self.scene,.15),.15)
        self.scene.unit_settings.scale_length=.001
        self.assertEqual(data.millimeters(self.scene,.15),.15)

    def test_02_metric_meters_convert_clearance_to_world_units(self):
        self.scene.unit_settings.system='METRIC'
        self.assertAlmostEqual(data.millimeters(self.scene,.15),.00015,places=9)
        self.assertAlmostEqual(data.export_scale(self.scene),1000,places=6)

    def test_03_scene_scale_and_imperial_are_respected(self):
        self.scene.unit_settings.system='METRIC';self.scene.unit_settings.scale_length=.001
        self.assertAlmostEqual(data.millimeters(self.scene,.15),.15,places=7)
        self.scene.unit_settings.system='IMPERIAL';self.scene.unit_settings.scale_length=.0254
        self.assertAlmostEqual(data.millimeters(self.scene,.15),.15/25.4,places=8)

    def test_04_migration_preserves_edited_mesh_transform_and_manual_size_mode(self):
        item,pin=self.legacy_pin();pin.auto_size=False
        pin.preview.data.vertices[0].co.x+=.0001
        original=connectors.fingerprint(pin.preview.data);matrix=pin.preview.matrix_basis.copy();width=pin.width_mm
        self.scene.unit_settings.system='METRIC'
        connectors.sync_scene_units(self.scene)
        self.assertAlmostEqual(pin.width_mm,width*1000,places=4)
        self.assertFalse(pin.auto_size);self.assertEqual(connectors.fingerprint(pin.preview.data),original)
        self.assertEqual(pin.preview.matrix_basis,matrix)
        connectors.refresh_pin(pin,self.scene)
        self.assertEqual(connectors.fingerprint(pin.preview.data),original)

    def test_05_shared_saved_plan_migrates_exactly_once(self):
        item,pin=self.legacy_pin();width=pin.width_mm
        saved=self.s.saved_plans.add();saved.source=self.obj
        paused=data.PLAN_LOADING;data.PLAN_LOADING=True
        try:plans.copy_outlines(self.s.outlines,saved.outlines)
        finally:data.PLAN_LOADING=paused
        other=saved.outlines[0].pins[0]
        self.assertEqual(other.preview,pin.preview)
        self.scene.unit_settings.system='METRIC'
        connectors.sync_scene_units(self.scene);connectors.sync_scene_units(self.scene)
        for p in (pin,other):
            self.assertAlmostEqual(p.width_mm,width*1000,places=4)
            self.assertAlmostEqual(p.unit_scale_hint,.001,places=8)

    def test_06_saved_legacy_scene_migrates_on_load(self):
        item,pin=self.legacy_pin();width=pin.width_mm;shape=connectors.fingerprint(pin.preview.data)
        self.scene.unit_settings.system='METRIC'
        path=ROOT/'test_results'/'legacy_metric_scene.blend'
        bpy.ops.wm.save_as_mainfile(filepath=str(path))
        bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
        pin=bpy.context.scene.contour_settings.outlines[0].pins[0]
        self.assertAlmostEqual(pin.width_mm,width*1000,places=4)
        self.assertEqual(connectors.fingerprint(pin.preview.data),shape)

    def test_07_physical_socket_gap_cannot_erase_the_cut_section(self):
        item,pin=self.legacy_pin();self.scene.unit_settings.system='METRIC'
        before=geo.mesh_metrics(self.obj.data)['volume']
        parts=workflow.build(bpy.context,self.s)
        after=sum(geo.mesh_metrics(o.data)['volume'] for o in parts)
        self.assertEqual(len(parts),2);self.assertLess(abs(before-after),before*.001)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        tool=connectors.socket_mesh(pin,self.scene,bpy.context.evaluated_depsgraph_get())
        matrix=connectors.world_matrix(pin.preview);axis=(matrix.to_3x3()@Vector((1,0,0))).normalized()
        values=[v.co.dot(axis) for v in tool.vertices]
        self.assertAlmostEqual(max(values)-min(values),data.millimeters(self.scene,pin.width_mm+.3),places=6)

    def test_08_auto_size_is_preserved_by_unit_migration(self):
        item,pin=self.legacy_pin();self.assertTrue(pin.auto_size)
        self.scene.unit_settings.system='METRIC';connectors.sync_scene_units(self.scene)
        self.assertTrue(pin.auto_size)

    def test_09_cut_preserves_an_uncut_inward_cavity_shell(self):
        self.s.connector_enabled=False
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
        inner=bmesh.ops.create_cube(bm,size=10)['verts']
        faces=list({f for v in inner for f in v.link_faces})
        bmesh.ops.reverse_faces(bm,faces=faces)
        bm.to_mesh(self.obj.data);bm.free();bpy.context.view_layer.update()
        previews.create_projected(bpy.context,self.s,[Vector((-15,6,0)),Vector((15,6,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),7000,places=3)

    def test_10_old_pocket_preview_is_rebuilt_in_physical_units(self):
        from contour_tools import actions,feedback,pocketpreview
        self.s.mode='GROOVE';self.s.depth_mm=.02;self.s.clearance_mm=.001;self.s.floor_mm=.01
        item=actions.add_outline(bpy.context,self.s,[Vector((x,y,.1)) for x,y in [(-.03,-.03),(.03,-.03),(.03,.03),(-.03,.03)]])
        feedback.prepare_item(bpy.context,item)
        self.scene.unit_settings.system='METRIC'
        self.assertFalse(pocketpreview.unit_matches(item,self.scene))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2);self.assertTrue(pocketpreview.unit_matches(item,self.scene))
        self.assertAlmostEqual(max(v.co.z for v in item.surface.data.vertices),.09983,places=6)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SceneUnits))
(ROOT/'test_results'/'scene_units.json').write_text(json.dumps({'tests':result.testsRun,'errors':len(result.errors),'failures':len(result.failures)}))
if not result.wasSuccessful():raise RuntimeError('Scene unit checks failed')
