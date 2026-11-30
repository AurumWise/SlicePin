"""Closed non-separating rims need another contact, not repeated drawing."""
import sys,math,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import bpy
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import geometry as geo,capture,feedback
contour_tools.register()


class ConnectedOutline(unittest.TestCase):
    def setUp(self):
        n,m=48,24
        def point(i,j):
            u=i*math.tau/n;v=j*math.tau/m
            return Vector(((3+math.cos(v))*math.cos(u),(3+math.cos(v))*math.sin(u),math.sin(v)))
        self.mesh=bpy.data.meshes.new('torus connection QA')
        self.mesh.from_pydata([point(i,j) for i in range(n) for j in range(m)],[],
            [(i*m+j,((i+1)%n)*m+j,((i+1)%n)*m+(j+1)%m,i*m+(j+1)%m) for i in range(n) for j in range(m)])
        self.loops=[[point(i,j) for j in range(m)] for i in (0,n//2)]
        self.live=None
    def tearDown(self):
        if self.live:self.live.close()
        bpy.data.meshes.remove(self.mesh)
    def test_01_line_closed_rim_reports_actual_connection(self):
        with self.assertRaises(geo.GeometryError) as caught:
            geo.surface_graph(self.mesh,self.loops[:1],modes=['LINE'])
        error=caught.exception
        self.assertEqual(error.reason,'CONNECTED');self.assertTrue(error.polygons);self.assertTrue(error.segments)
        # The path goes around the remote side of the handle, beyond the rim.
        self.assertTrue(any(p.x<-1 for face in error.polygons for p in face))
    def test_02_polygon_rim_reports_actual_connection(self):
        with self.assertRaises(geo.GeometryError) as caught:
            geo.surface_graph(self.mesh,self.loops[:1],modes=['POLYGONS'])
        self.assertEqual(caught.exception.reason,'CONNECTED');self.assertTrue(caught.exception.polygons)
    def test_03_two_rims_jointly_split_and_close_the_source(self):
        parts,_=geo.surface_split(self.mesh,self.loops,prepared_graph=geo.surface_graph(self.mesh,self.loops,modes=['LINE','LINE']))
        try:
            self.assertEqual(len(parts),2)
            for mesh in parts:self.assertEqual(geo.mesh_metrics(mesh)['nonmanifold'],0)
        finally:
            for mesh in parts:bpy.data.meshes.remove(mesh)
    def session(self,editing=False,total=1):
        s=NS(projected=False,mode='SURFACE',editing=editing,total=total,completed=[],points=list(self.loops[0]),
             live=NS(worker=None,pending=False,error='connected',reason='CONNECTED',checked=False,mode='LINE'),
             area=NS(tag_redraw=Mock()),settings=NS(outlines=[],status=''),scale=10,missed=False,down=False,
             refresh_live=Mock(),header=Mock(),report=Mock(),command=None)
        s.finish=lambda context:capture.CT_OT_draw.finish(s,context)
        return s
    def test_04_add_contact_preserves_first_and_starts_next(self):
        s=self.session();s.command='ADD_CONTACT';original=list(s.points)
        result=capture.CT_OT_draw.modal(s,bpy.context,NS(type='NOTHING',value='NOTHING'))
        self.assertEqual(result,{'RUNNING_MODAL'});self.assertEqual(s.total,2)
        self.assertEqual(s.completed,[original]);self.assertEqual(s.points,[])
    def test_05_preconfigured_second_contact_is_reachable(self):
        s=self.session(total=2)
        self.assertEqual(s.finish(bpy.context),{'RUNNING_MODAL'})
        self.assertEqual(len(s.completed),1);self.assertFalse(s.points)
    def test_06_editing_can_extend_the_saved_contact(self):
        s=self.session(editing=True);s.command='ADD_CONTACT'
        capture.CT_OT_draw.modal(s,bpy.context,NS(type='NOTHING',value='NOTHING'))
        self.assertTrue(s.editing);self.assertEqual(len(s.completed),1);self.assertEqual(s.total,2)
    def test_07_another_connection_still_blocks_final_finish(self):
        s=self.session();points=list(s.points)
        s.finish(bpy.context)
        self.assertEqual(s.points,points);self.assertFalse(s.completed)
    def test_08_malformed_rim_cannot_be_accepted_as_first_contact(self):
        s=self.session(total=2);s.live.reason='';s.live.error='seam error';points=list(s.points)
        s.finish(bpy.context)
        self.assertEqual(s.points,points);self.assertFalse(s.completed)
    def test_09_background_preserves_connection_reason_and_joint_approval(self):
        self.live=feedback.LivePreview(self.mesh);self.live.enable_async()
        for loops,success in ((self.loops[:1],False),(self.loops,True)):
            self.live.update(loops);deadline=time.monotonic()+35
            while self.live.pending and time.monotonic()<deadline:
                self.live.validate(immediate=True);time.sleep(.025)
            self.assertFalse(self.live.pending);self.assertFalse(self.live.async_failed)
            self.assertEqual(self.live.checked,success,self.live.error)
            self.assertEqual(self.live.reason,'' if success else 'CONNECTED')
    def finish_pair(self,editing):
        from contour_tools import actions,workflow
        settings=bpy.context.scene.contour_settings
        obj=bpy.data.objects.new('pair source',self.mesh);bpy.context.scene.collection.objects.link(obj)
        bpy.context.view_layer.update()
        settings.source=obj;settings.mode='SURFACE';settings.surface_cut_mode='LINE';settings.connector_enabled=False
        try:
            s=self.session(editing=editing,total=2);s.settings=settings
            s.completed=[self.loops[0]];s.points=self.loops[1];s.cleanup=Mock()
            s.live.error='';s.live.reason='';s.live.checked=True
            if editing:s.edit_item=actions.add_outline(bpy.context,settings,self.loops[0],method='FREEHAND')
            self.assertEqual(s.finish(bpy.context),{'FINISHED'})
            self.assertEqual(len(settings.outlines),2)
            self.assertTrue(all(not item.surface_error for item in settings.outlines))
            self.assertEqual(len({item.batch_uid for item in settings.outlines}),1)
            workflow.build(bpy.context,settings)
            self.assertEqual(len(workflow.results(settings)),2)
        finally:
            for result in list(workflow.results(settings)):workflow.remove_object(result)
            while settings.outlines:actions.delete_outline(settings,len(settings.outlines)-1)
            settings.source=None;bpy.data.objects.remove(obj,do_unlink=True)
    def test_10_full_finish_and_build_of_two_new_contacts(self):self.finish_pair(False)
    def test_11_full_finish_and_build_when_extending_saved_contact(self):self.finish_pair(True)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(ConnectedOutline))
if not result.wasSuccessful():raise RuntimeError('Connected-outline regression failed')
