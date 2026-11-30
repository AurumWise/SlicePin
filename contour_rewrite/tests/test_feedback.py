"""Live edit feedback, localized failures, persistence and cancellation safety."""
import sys,math,json,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,capture,connectors,feedback,geometry as geo,workflow,textflow
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


class Feedback(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.source=None;self.s.saved_plans.clear();self.s.outlines.clear()
        self.s.mode='SURFACE';self.s.connector_enabled=False;self.s.surface_cut_mode='LINE'
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
        mesh=bpy.data.meshes.new('feedback cube');bm.to_mesh(mesh);bm.free()
        self.obj=bpy.data.objects.new('feedback cube',mesh);bpy.context.scene.collection.objects.link(self.obj)
        bpy.context.view_layer.objects.active=self.obj;bpy.context.view_layer.update();self.s.source=self.obj
        self.mesh=geo.snapshot(self.obj,bpy.context.evaluated_depsgraph_get())
        self.good=[Vector((x,y,10)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]]
        self.bad=[self.good[i] for i in (0,2,3,1)]
    def tearDown(self):
        if self.mesh.name in bpy.data.meshes:bpy.data.meshes.remove(self.mesh)
    def test_01_fill_from_three_points_without_changing_source(self):
        before=connectors.fingerprint(self.obj.data);objects=len(bpy.data.objects)
        live=feedback.LivePreview(self.mesh);live.update([self.good[:3]])
        self.assertTrue(live.surface);self.assertFalse(live.checked)
        self.assertEqual(connectors.fingerprint(self.obj.data),before);self.assertEqual(len(bpy.data.objects),objects)
    def test_02_moving_a_node_updates_fill_immediately(self):
        live=feedback.LivePreview(self.mesh);live.update([self.good])
        original=tuple(tuple(p) for tri in live.surface for p in tri)
        moved=[p.copy() for p in self.good];moved[1].x=6
        live.update([moved]);self.assertNotEqual(original,tuple(tuple(p) for tri in live.surface for p in tri))
        self.assertFalse(live.checked);self.assertTrue(live.pending)
    def test_03_crossing_segments_and_local_red_faces(self):
        live=feedback.LivePreview(self.mesh);live.update([self.bad])
        self.assertTrue(live.error);self.assertEqual(len(live.edges),2);self.assertTrue(live.red)
        self.assertTrue(all(abs(p.z-10)<1e-6 for tri in live.red for p in tri))
        self.assertEqual(live.validate(),False)  # Debounced: no full mesh rebuild on the input event.
    def test_04_repair_removes_red_and_checks_exact_seam(self):
        live=feedback.LivePreview(self.mesh);live.update([self.bad]);live.validate(force=True)
        live.update([self.good]);live.validate(force=True)
        self.assertEqual(live.error,'');self.assertTrue(live.checked);self.assertFalse(live.red);self.assertFalse(live.edges)
    def test_05_failed_cap_keeps_contour_and_red_feedback(self):
        item=actions.add_outline(bpy.context,self.s,self.bad)
        with self.assertRaises(geo.GeometryError):caps.prepare(bpy.context,item)
        self.assertTrue(item.surface_error);self.assertIsNotNone(item.helper);self.assertIsNotNone(item.diagnostic)
        self.assertEqual(item.diagnostic.get('contour_problem_segments'),2)
        self.assertNotIn(item.diagnostic,workflow.results(self.s));self.assertTrue(actions.CT_OT_build.poll(bpy.context))
        with self.assertRaises(geo.GeometryError):workflow.build(bpy.context,self.s)
        self.assertEqual(workflow.results(self.s),[])
        capture.replace_points(item,self.good);caps.prepare(bpy.context,item)
        self.assertEqual(item.surface_error,'');self.assertIsNone(item.diagnostic);self.assertTrue(actions.CT_OT_build.poll(bpy.context))
    def test_06_diagnostic_deleted_with_its_contour(self):
        item=actions.add_outline(bpy.context,self.s,self.bad)
        with self.assertRaises(geo.GeometryError):caps.prepare(bpy.context,item)
        name=item.diagnostic.name;actions.delete_outline(self.s,0)
        self.assertNotIn(name,bpy.data.objects)
    def test_07_wrapped_pocket_preview_uses_skin(self):
        self.s.source=None;bpy.data.objects.remove(self.obj,do_unlink=True)
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=24,v_segments=12,radius=10)
        mesh=bpy.data.meshes.new('wrapped QA');bm.to_mesh(mesh);bm.free()
        self.obj=bpy.data.objects.new('wrapped QA',mesh);bpy.context.scene.collection.objects.link(self.obj)
        bpy.context.view_layer.update();self.s.source=self.obj
        bpy.data.meshes.remove(self.mesh);self.mesh=geo.snapshot(self.obj,bpy.context.evaluated_depsgraph_get())
        live=feedback.LivePreview(self.mesh,kind='GROOVE')
        loop=[Vector((0,10*math.cos(i*math.tau/24),10*math.sin(i*math.tau/24))) for i in range(24)]
        live.update([loop]);live.validate(force=True)
        self.assertTrue(live.checked,live.error);self.assertTrue(live.surface)
        self.assertTrue(all(abs(p.length-10)<.01 for tri in live.surface for p in tri))
    def test_08_groove_bad_then_repaired(self):
        self.s.mode='GROOVE';item=actions.add_outline(bpy.context,self.s,self.bad)
        with self.assertRaises(geo.GeometryError):feedback.prepare_item(bpy.context,item)
        self.assertTrue(item.diagnostic);capture.replace_points(item,self.good);feedback.prepare_item(bpy.context,item)
        self.assertIsNone(item.diagnostic);self.assertEqual(item.surface_error,'')
    def test_09_build_failure_creates_feedback_and_preserves_previous_result(self):
        # Deformation can pass the outline stage but leave the solid at Build.
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=24,v_segments=12,radius=10)
        bm.to_mesh(self.obj.data);bm.free();bpy.context.view_layer.update()
        loop=[Vector((10*math.cos(i*math.tau/24),10*math.sin(i*math.tau/24),0)) for i in range(24)]
        item=actions.add_outline(bpy.context,self.s,loop);cap=caps.prepare(bpy.context,item)
        parts=workflow.build(bpy.context,self.s);names={p.name for p in parts}
        count=cap['contour_boundary_count']
        cap.data.vertices[count].co.z=50;cap['contour_deformed']=True
        with self.assertRaises(geo.GeometryError):workflow.build(bpy.context,self.s)
        self.assertEqual({p.name for p in workflow.results(self.s)},names)
        self.assertTrue(item.diagnostic);self.assertTrue(item.surface_error)
    def test_10_pending_revision_does_not_show_stale_green(self):
        live=feedback.LivePreview(self.mesh);live.update([self.good]);live.validate(force=True)
        moved=list(self.good);moved[0]=Vector((-3,-4,10));live.update([moved])
        self.assertFalse(live.checked);self.assertTrue(live.pending)
        with patch.object(geo,'surface_graph',side_effect=AssertionError('must not run immediately')):
            self.assertFalse(live.validate())
    def test_11_width_wrap_reflows_and_removes_embedded_newlines(self):
        text='Модель готова.\nОсталось разрезать её для печати.'
        wide=textflow.wrap(text,200,len);narrow=textflow.wrap(text,22,len)
        self.assertEqual(wide,['Модель готова. Осталось разрезать её для печати.'])
        self.assertGreater(len(narrow),len(wide));self.assertEqual(' '.join(narrow),wide[0])
        self.assertTrue(all(len(line)<=22 for line in narrow))
    def test_12_cancel_live_edit_does_not_touch_saved_surface(self):
        item=actions.add_outline(bpy.context,self.s,self.good);caps.prepare(bpy.context,item)
        cap=item.surface;before=connectors.fingerprint(cap.data)
        live=feedback.LivePreview(self.mesh);live.update([self.bad]);live.validate(force=True)
        self.assertEqual(item.surface,cap);self.assertEqual(connectors.fingerprint(cap.data),before)
        self.assertEqual(item.surface_error,'');self.assertIsNone(item.diagnostic)

    def test_13_missing_cap_triangle_reports_its_three_edges(self):
        positions,faces,count=caps.make_patch(self.good)
        hole=next(face for face in faces if all(i>=count for i in face))
        damaged=[face for face in faces if face is not hole]
        with self.assertRaises(geo.GeometryError) as caught:caps.check_patch((positions,damaged,count))
        error=caught.exception;self.assertEqual(len(error.segments),3);self.assertTrue(error.polygons)
        expected={tuple(sorted((tuple(positions[a]),tuple(positions[b])))) for a,b in zip(hole,hole[1:]+hole[:1])}
        actual={tuple(sorted((tuple(a),tuple(b)))) for a,b in error.segments}
        self.assertEqual(expected,actual);self.assertIsNotNone(error.patch)

    def test_14_build_reports_hole_in_manually_edited_contact(self):
        item=actions.add_outline(bpy.context,self.s,self.good);surface=caps.prepare(bpy.context,item)
        count=surface['contour_boundary_count'];bm=bmesh.new();bm.from_mesh(surface.data)
        hole=next(f for f in bm.faces if all(v.index>=count for v in f.verts))
        bmesh.ops.delete(bm,geom=[hole],context='FACES_ONLY');bm.to_mesh(surface.data);bm.free()
        with self.assertRaisesRegex(geo.GeometryError,'состыковать'):workflow.build(bpy.context,self.s)
        self.assertTrue(item.diagnostic);self.assertTrue(item.surface_error)
        self.assertGreater(len(item.diagnostic.data.polygons),0);self.assertIsNotNone(item.helper)

    def test_15_opening_editor_keeps_saved_seam_error_until_edit(self):
        item=actions.add_outline(bpy.context,self.s,self.good);surface=caps.prepare(bpy.context,item)
        count=surface['contour_boundary_count'];bm=bmesh.new();bm.from_mesh(surface.data)
        hole=next(f for f in bm.faces if all(v.index>=count for v in f.verts))
        bmesh.ops.delete(bm,geom=[hole],context='FACES_ONLY');bm.to_mesh(surface.data);bm.free()
        live=feedback.LivePreview(self.mesh);live.update([self.good]);live.restore(item)
        self.assertTrue(live.error);self.assertTrue(live.red);self.assertEqual(len(live.edges),3)
        self.assertFalse(live.pending);self.assertFalse(live.checked)
        self.assertEqual(item.surface_error,'')  # Merely opening an editor is reversible.
        moved=[p.copy() for p in self.good];moved[0].x+=.2;live.update([moved]);live.validate(force=True)
        self.assertEqual(live.error,'');self.assertTrue(live.checked)

    def test_16_failed_draft_waits_for_exact_surface(self):
        live=feedback.LivePreview(self.mesh)
        with patch.object(feedback,'draft_patch',side_effect=geo.GeometryError('Draft projection folded')):
            live.update([self.good])
        self.assertTrue(live.pending)
        self.assertFalse(live.error)
        self.assertFalse(live.red)
        live.validate(force=True)
        self.assertTrue(live.checked)

    def test_17_unsent_revision_does_not_poll_a_finished_worker(self):
        live=feedback.LivePreview(self.mesh)
        live.update([self.good])
        live.worker=Mock()
        live.worker.poll.side_effect=RuntimeError('Previous worker stopped after idle timeout')
        with patch.object(feedback,'perf_counter',return_value=live.changed):
            self.assertFalse(live.poll_async())
        live.worker.poll.assert_not_called()
        live.worker.submit.assert_not_called()
        self.assertTrue(live.pending)
        self.assertFalse(live.async_failed)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Feedback))
(ROOT/'test_results'/'feedback.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Live feedback checks failed')
