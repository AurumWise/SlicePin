"""Lost button events and exact asynchronous validation of the latest sketch."""
import sys,json,math,time,tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch,Mock
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import capture,feedback,geometry as geo,connectors
from contour_tools.check_worker import Validator,write_mesh,read_mesh
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


class Input(unittest.TestCase):
    def setUp(self):
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
        self.mesh=bpy.data.meshes.new('input QA');bm.to_mesh(self.mesh);bm.free()
        self.good=[Vector((x,y,10)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]]
        self.bad=[self.good[i] for i in (0,2,3,1)];self.live=None
    def tearDown(self):
        if self.live:self.live.close()
        bpy.data.meshes.remove(self.mesh)
    def session(self):
        session=NS(command=None,down=False,drag_target=None,live=None,projected=False,editing=False,
                   method='POLYLINE',points=[],completed=[],scale=35,rv3d=None,
                   region=NS(x=0,y=0,width=1000,height=1000),area=NS(regions=[],tag_redraw=Mock()),
                   report=Mock(),finish_requested=False)
        session.settings=NS(outlines=[])
        session.hit=lambda event,require_region=False:Vector((event.mouse_x/20,event.mouse_y/20,10))
        session.refresh_live=lambda:None
        return session
    def event(self,value,x=100,y=100,type='LEFTMOUSE'):
        return NS(type=type,value=value,mouse_x=x,mouse_y=y,ctrl=False)
    def test_01_ten_presses_including_double_clicks_add_ten_nodes(self):
        session=self.session();context=NS(preferences=NS(system=NS(ui_scale=1)))
        with patch.object(capture.view3d_utils,'location_3d_to_region_2d',return_value=None):
            for i in range(10):
                event=self.event('DOUBLE_CLICK' if i%2 else 'PRESS',100+i*30,100+(i%3)*50)
                capture.CT_OT_draw.modal(session,context,event)
                capture.CT_OT_draw.modal(session,context,self.event('RELEASE',event.mouse_x,event.mouse_y))
        self.assertEqual(len(session.points),10)
    def test_02_double_notification_at_same_hit_is_not_two_points(self):
        session=self.session();context=NS(preferences=NS(system=NS(ui_scale=1)))
        capture.CT_OT_draw.modal(session,context,self.event('PRESS'))
        capture.CT_OT_draw.modal(session,context,self.event('DOUBLE_CLICK'))
        self.assertEqual(len(session.points),1)
    def test_03_ortho_ray_starts_near_source_not_far_clip(self):
        session=self.session();session.reference=Vector((0,0,0));session.scale=35
        session.rv3d=NS(is_perspective=False)
        session.tree=NS(ray_cast=Mock(return_value=(Vector((1,2,10)),None,None,None)))
        with (patch.object(capture.view3d_utils,'region_2d_to_origin_3d',return_value=Vector((1,2,1e12))) as origin,
              patch.object(capture.view3d_utils,'region_2d_to_vector_3d',return_value=Vector((0,0,-1)))):
            hit=capture.CT_OT_draw.hit(session,self.event('PRESS'),True)
        self.assertEqual(origin.call_args.kwargs['clamp'],0.)
        self.assertEqual(hit,Vector((1,2,10)))
        self.assertAlmostEqual(session.tree.ray_cast.call_args.args[0].z,70.,places=3)
    def test_04_mouse_input_never_builds_harmonic_cap_or_source_graph(self):
        live=feedback.LivePreview(self.mesh)
        with (patch('contour_tools.caps.make_patch',side_effect=AssertionError('harmonic rebuild during click')),
              patch.object(geo,'surface_graph',side_effect=AssertionError('mesh rebuild during click'))):
            live.update([self.good])
        self.assertTrue(live.surface);self.assertFalse(live.checked)
    def test_05_mouse_motion_postpones_sync_idle_check(self):
        live=feedback.LivePreview(self.mesh);live.update([self.good]);live.changed-=10
        live.touch()
        with patch.object(geo,'surface_graph',side_effect=AssertionError('checking while moving')):
            self.assertFalse(live.validate())
    def test_06_timer_never_validates_while_mouse_is_held(self):
        session=self.session();session.down=True;session.live=NS(validate=Mock())
        capture.CT_OT_draw.modal(session,NS(),self.event('NOTHING',type='TIMER'))
        session.live.validate.assert_not_called()
    def test_07_mesh_snapshot_roundtrip_matches_world_geometry(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'test_results') as directory:
            path=Path(directory)/'source.bin';write_mesh(self.mesh,path);other=read_mesh(path)
            try:self.assertEqual(connectors.fingerprint(self.mesh,topology=True),connectors.fingerprint(other,topology=True))
            finally:bpy.data.meshes.remove(other)
    def wait_live(self):
        deadline=time.monotonic()+25
        while self.live.pending and time.monotonic()<deadline:
            self.live.validate(immediate=True);time.sleep(.025)
        self.assertFalse(self.live.pending,self.live.message)
        self.assertFalse(self.live.async_failed,self.live.message)
    def test_08_real_background_check_passes_and_reports_red_failure(self):
        self.live=feedback.LivePreview(self.mesh);self.live.enable_async();self.assertIsNotNone(self.live.worker)
        directory=self.live.worker.directory;before=connectors.fingerprint(self.mesh)
        self.live.update([self.good]);self.wait_live()
        self.assertTrue(self.live.checked,self.live.error)
        self.live.update([self.bad]);self.wait_live()
        self.assertFalse(self.live.checked);self.assertTrue(self.live.error);self.assertTrue(self.live.red)
        self.assertEqual(connectors.fingerprint(self.mesh),before)
        self.live.close();self.assertFalse(directory.exists())
    def test_09_old_worker_result_cannot_approve_new_points(self):
        live=feedback.LivePreview(self.mesh);live.update([self.good]);old=live.revision
        live.worker=NS(submit=Mock(),poll_progress=Mock(return_value=None),
                       poll=Mock(return_value={'revision':old,'checked':True,'error':'','surface':[],'red':[],'edges':[]}))
        live.update([self.bad]);live.validate(immediate=True)
        self.assertFalse(live.checked);self.assertTrue(live.pending);self.assertTrue(live.error)
    def test_10_finish_waits_for_current_check_and_keeps_points_on_seam_error(self):
        session=self.session();session.points=list(self.good);points=list(session.points)
        session.live=NS(worker=object(),pending=True,validate=Mock(),error='',checked=False)
        self.assertEqual(capture.CT_OT_draw.finish(session,bpy.context),{'RUNNING_MODAL'})
        self.assertTrue(session.finish_requested);self.assertEqual(session.points,points)
        session.live.pending=False;session.live.error='Не удалось состыковать гладкую поверхность с краем'
        self.assertEqual(capture.CT_OT_draw.finish(session,bpy.context),{'RUNNING_MODAL'})
        self.assertEqual(session.points,points);self.assertFalse(session.finish_requested)

    def test_11_dense_source_is_fully_checked_in_background(self):
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=256,v_segments=256,radius=10)
        bm.to_mesh(self.mesh);bm.free();self.assertGreater(len(self.mesh.polygons),60000)
        points=[Vector((10*math.cos(i*math.tau/128),10*math.sin(i*math.tau/128),0)) for i in range(128)]
        self.live=feedback.LivePreview(self.mesh);self.live.enable_async()
        self.live.update([points]);self.wait_live()
        self.assertTrue(self.live.checked,self.live.error)
        self.assertTrue(self.live.surface)

    def test_12_ray_miss_is_visible_and_next_hit_clears_message(self):
        session=self.session();session.hit=lambda *args,**kwargs:None
        context=NS(preferences=NS(system=NS(ui_scale=1)))
        capture.CT_OT_draw.modal(session,context,self.event('PRESS'))
        self.assertEqual(len(session.points),0);self.assertTrue(session.click_warning)
        session.hit=lambda *args,**kwargs:Vector((1,2,10))
        capture.CT_OT_draw.modal(session,context,self.event('DOUBLE_CLICK'))
        self.assertEqual(len(session.points),1);self.assertEqual(session.click_warning,'')

    def test_13_preview_uses_same_bound_coordinates_as_final_transformed_helper(self):
        from contour_tools import actions,workflow
        from mathutils import Matrix,Euler
        obj=bpy.data.objects.new('transformed input',self.mesh);bpy.context.scene.collection.objects.link(obj)
        obj.matrix_world=Matrix.Translation((5000,-20000,7))@Euler((.2,.5,.3)).to_matrix().to_4x4()@Matrix.Diagonal((1.25,.9,1.5,1))
        bpy.context.view_layer.update();settings=bpy.context.scene.contour_settings
        settings.source=obj;settings.mode='SURFACE';settings.connector_enabled=False;settings.surface_cut_mode='LINE'
        mesh=geo.snapshot(obj,bpy.context.evaluated_depsgraph_get())
        try:
            points=[obj.matrix_world@p for p in self.good]
            expected=capture.prepared_points(points,obj.matrix_world,geo.mesh_bvh(mesh),obj.dimensions.length*1e-6,True)
            item=actions.add_outline(bpy.context,settings,points,method='FREEHAND')
            actual=workflow.outlines_world(item)
            self.assertEqual(len(expected),len(actual))
            self.assertLess(max((a-b).length for a,b in zip(expected,actual)),1e-6)
            actions.delete_outline(settings,len(settings.outlines)-1)
        finally:
            bpy.data.meshes.remove(mesh);settings.source=None;bpy.data.objects.remove(obj,do_unlink=True)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Input))
(ROOT/'test_results'/'input.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Input/async checks failed')
