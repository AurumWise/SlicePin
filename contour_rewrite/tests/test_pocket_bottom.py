import sys,math,json,unittest
from pathlib import Path
from types import SimpleNamespace
import bpy,bmesh
from mathutils import Vector,Matrix
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,workflow,pockets,pocketpreview as preview,feedback,geometry as geo,plans
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class PocketBottom(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings
        self.s.source=None;self.s.outlines.clear();self.s.saved_plans.clear();self.s.active=-1
        self.s.mode='GROOVE';self.s.size_basis='MODEL_MM';self.s.surface_cut_mode='LINE'
        self.s.depth_mm=2;self.s.floor_mm=.4;self.s.bottom_gap_mm=.15;self.s.clearance_mm=.15
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
        mesh=bpy.data.meshes.new('bottom cube');bm.to_mesh(mesh);bm.free()
        obj=bpy.data.objects.new('bottom cube',mesh);bpy.context.scene.collection.objects.link(obj)
        self.s.source=obj;bpy.context.view_layer.objects.active=obj;bpy.context.view_layer.update()

    def item(self):
        item=actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(-3,-3),(3,-3),(3,3),(-3,3)]])
        feedback.prepare_item(bpy.context,item);return item

    def test_01_bottom_matches_cavity_not_insert(self):
        item=self.item();obj=item.surface
        self.assertTrue(obj.get('contour_pocket_bottom'));self.assertTrue(obj.hide_get())
        self.assertFalse(item.surface_error)
        insert,cavity=pockets.volumes(self.s.source.data,workflow.outlines_world(item),2,.15,.15,.4,cut_mode='LINE')
        matrix=preview.world_matrix(obj)
        for v in obj.data.vertices:
            p=matrix@v.co
            self.assertAlmostEqual(p.z,7.85,places=4)
            self.assertLess(min((p-x.co).length for x in cavity.vertices),1e-4)
        self.assertAlmostEqual(min(v.co.z for v in insert.vertices),8,places=4)

    def test_02_depth_changes_never_reroute_or_rebuild_boolean(self):
        item=self.item();original=geo.surface_graph
        geo.surface_graph=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('Mouse depth edit rerouted source'))
        try:
            for depth in [1.,2.,3.,4.,2.5]:item.depth_mm=depth
        finally:geo.surface_graph=original
        for v in item.surface.data.vertices:self.assertAlmostEqual(v.co.z,7.35,places=4)
        self.assertEqual(item.surface_error,'')

    def test_03_thin_wall_is_red_and_editable_then_recovers(self):
        item=self.item();helper=item.helper
        item.depth_mm=19.7
        self.assertTrue(item.surface_error);self.assertTrue(item.surface['contour_pocket_bad'])
        self.assertEqual(item.helper,helper);self.assertFalse(actions.CT_OT_build.poll(bpy.context))
        item.depth_mm=2
        self.assertFalse(item.surface_error);self.assertFalse(item.surface['contour_pocket_bad'])
        self.assertTrue(actions.CT_OT_build.poll(bpy.context))

    def test_04_build_uses_depth_changed_by_preview(self):
        item=self.item();item.depth_mm=3.2
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        insert=next(o for o in parts if o.get('contour_is_insert'))
        self.assertAlmostEqual(min(v.co.z for v in insert.data.vertices),6.8,places=4)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_05_cancel_restores_parameter_and_bottom(self):
        item=self.item();initial=[v.co.copy() for v in item.surface.data.vertices]
        item.depth_mm=4
        session=SimpleNamespace(closed=False,item=item,original=2,area=SimpleNamespace(header_text_set=lambda x:None,tag_redraw=lambda:None))
        # An operator instance normally belongs to SESSIONS; a hashable test double
        # exercises the same cleanup path without installing a UI modal handler.
        class Session:
            closed=False;original=2
        session=Session();session.item=item;session.area=SimpleNamespace(header_text_set=lambda x:None,tag_redraw=lambda:None)
        preview.CT_OT_pocket_bottom.cleanup(session)
        self.assertEqual(item.depth_mm,2)
        self.assertLess(max((v.co-p).length for v,p in zip(item.surface.data.vertices,initial)),1e-6)

    def test_06_wrapping_surface_has_local_not_global_normals(self):
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=4)
        bm.to_mesh(self.s.source.data);bm.free();bpy.context.view_layer.update()
        self.s.depth_mm=.5;self.s.floor_mm=.2
        loop=[Vector((0,4*math.cos(i*math.tau/48),4*math.sin(i*math.tau/48))) for i in range(48)]
        item=actions.add_outline(bpy.context,self.s,loop);feedback.prepare_item(bpy.context,item)
        self.assertTrue(item.surface['contour_pocket_wrapped'])
        normals=[d.vector for d in item.surface.data.attributes['pocket_normal'].data]
        self.assertLess(min(n.dot(normals[0]) for n in normals),-.8)
        before=[v.co.copy() for v in item.surface.data.vertices];item.depth_mm=.7
        directions=[(v.co-p).normalized() for v,p in zip(item.surface.data.vertices,before)]
        self.assertLess(min(n.dot(directions[0]) for n in directions),-.8)
        if item.surface_error:
            print('BAD WALLS',[(i,tuple(item.surface.data.attributes['pocket_rest'].data[i].vector),tuple(item.surface.data.attributes['pocket_normal'].data[i].vector),item.surface.data.attributes['pocket_wall'].data[i].value) for i in item.surface.get('contour_pocket_bad',[])][:10],flush=True)
        self.assertFalse(item.surface_error)

    def test_07_plan_copy_retains_bottom_and_depth(self):
        item=self.item();item.depth_mm=3
        plan=self.s.saved_plans.add();plans.copy_outlines(self.s.outlines,plan.outlines)
        self.assertEqual(plan.outlines[0].surface,item.surface)
        self.assertEqual(plan.outlines[0].depth_mm,3)

    def test_08_scale_and_scene_units(self):
        self.s.size_basis='SCENE';bpy.context.scene.unit_settings.scale_length=.001
        item=self.item();item.depth_mm=1.5
        for v in item.surface.data.vertices:self.assertAlmostEqual(v.co.z,8.35,places=4)
        self.s.source.matrix_world=Matrix.Translation((7,3,2))@Matrix.Diagonal((2,1,.5,1))
        bpy.context.view_layer.update();preview.prepare(bpy.context,item)
        matrix=preview.world_matrix(item.surface)
        for v in item.surface.data.vertices:self.assertAlmostEqual((matrix@v.co).z,5.35,places=3)

    def test_09_bottom_attributes_survive_save_and_load(self):
        item=self.item();item.depth_mm=3
        path=ROOT/'test_results'/'pocket_bottom_persistence.blend'
        bpy.ops.wm.save_as_mainfile(filepath=str(path))
        bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
        item=bpy.context.scene.contour_settings.outlines[0]
        self.assertTrue(item.surface.get('contour_pocket_bottom'))
        item.depth_mm=4
        self.assertFalse(item.surface_error)
        for v in item.surface.data.vertices:self.assertAlmostEqual(v.co.z,5.85,places=4)

    def test_10_mode_change_cannot_clear_invalid_depth(self):
        item=self.item();item.depth_mm=19.7
        item.surface_cut_mode='POLYGONS'
        self.assertTrue(item.surface_error)
        self.assertFalse(actions.CT_OT_build.poll(bpy.context))
        item.depth_mm=2
        self.assertFalse(item.surface_error)

suite=unittest.defaultTestLoader.loadTestsFromTestCase(PocketBottom)
result=unittest.TextTestRunner(verbosity=2).run(suite)
(ROOT/'test_results'/'pocket_bottom.json').write_text(json.dumps({'tests':result.testsRun,'errors':len(result.errors),'failures':len(result.failures)}))
if not result.wasSuccessful():raise RuntimeError('Pocket bottom tests failed')
