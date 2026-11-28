"""A folded contour needs a spatial disk, with faces constrained to the solid."""
import sys,json,math,time,unittest
from pathlib import Path
from unittest.mock import patch
import bpy
import bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
import contour_tools
from contour_tools import caps,geometry as geo,connectors,feedback,volume_caps,workflow
from curved_fixture import curved_tube
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


class SpatialCaps(unittest.TestCase):
    def setUp(self):
        self.mesh,self.loop=curved_tube();self.live=None
        self.bm,self.routes,self.groups=geo.surface_graph(self.mesh,[self.loop],require_split=False,modes=['LINE'])
    def tearDown(self):
        if self.live:self.live.close()
        self.bm.free();bpy.data.meshes.remove(self.mesh);volume_caps.CANCEL_TEST=None
    def make(self):return caps.for_graph(self.mesh,self.bm,self.routes[0],self.groups)
    def test_01_flat_chart_fails_but_spatial_disk_fits(self):
        ring=[self.bm.verts[i].co.copy() for i in self.routes[0]]
        with self.assertRaises(geo.GeometryError):caps.make_patch(ring)
        result=self.make();caps.validate(self.mesh,result)
        self.assertEqual(result[2],len(ring));self.assertEqual(result[0][:len(ring)],ring)
    def test_02_no_triangle_bridges_the_c_shaped_air_gap(self):
        positions,faces,_=self.make()
        for face in faces:
            ps=[positions[i] for i in face]
            for p in ps+[sum(ps,Vector())/len(ps)]+[(a+b)*.5 for a,b in zip(ps,ps[1:]+ps[:1])]:
                self.assertLessEqual(abs(math.atan2(p.y,p.x)),2.50001)
                # Account for the chord sag of the fixture's angular quads.
                envelope=2+12*(1-math.cos(5/64))+1e-4
                self.assertLessEqual(math.hypot(math.hypot(p.x,p.y)-10,p.z),envelope)
    def test_03_vertex_only_containment_is_not_sufficient(self):
        positions=[Vector((10*math.cos(t),10*math.sin(t),0)) for t in (-2.,2.,0.)]
        with self.assertRaisesRegex(geo.GeometryError,'вне модели'):caps.validate(self.mesh,(positions,[(0,1,2)],3))
    def test_04_split_is_closed_and_conserves_volume(self):
        before=geo.mesh_metrics(self.mesh)
        parts,_=geo.surface_split(self.mesh,[self.loop],prepared_graph=None)
        try:
            self.assertEqual(len(parts),2)
            metrics=[geo.mesh_metrics(p) for p in parts]
            self.assertEqual(sum(p['nonmanifold'] for p in metrics),0)
            self.assertTrue(all(p['volume']>1 for p in metrics))
            self.assertAlmostEqual(sum(p['volume'] for p in metrics),before['volume'],places=3)
        finally:
            for p in parts:bpy.data.meshes.remove(p)
    def test_05_draft_hides_triangles_over_air(self):
        tree=geo.mesh_bvh(self.mesh)
        positions=[Vector((10*math.cos(t),10*math.sin(t),0)) for t in (-2.,2.,0.)]
        self.assertFalse(feedback.contained_draft((positions,[(0,1,2)],3),tree,1e-6))
    def test_06_new_revision_cancels_spatial_work_without_publishing_error(self):
        volume_caps.CANCEL_TEST=lambda:True
        with self.assertRaises(InterruptedError):self.make()
    def test_07_worker_checks_spatial_disk_before_blue_state(self):
        self.live=feedback.LivePreview(self.mesh);self.live.enable_async();self.live.update([self.loop])
        deadline=time.monotonic()+20
        while self.live.pending and time.monotonic()<deadline:
            self.live.validate(immediate=True);time.sleep(.025)
        self.assertFalse(self.live.async_failed,self.live.message)
        self.assertTrue(self.live.checked,self.live.error);self.assertFalse(self.live.red)
    def test_08_source_geometry_is_unchanged(self):
        before=connectors.fingerprint(self.mesh,topology=True);self.make()
        self.assertEqual(connectors.fingerprint(self.mesh,topology=True),before)

    def test_09_boolean_preserves_closed_input_when_welding_would_break_it(self):
        bm=bmesh.new()
        for z in (-1,1):
            result=bmesh.ops.create_cube(bm,size=2)
            bmesh.ops.translate(bm,verts=result['verts'],vec=Vector((0,0,z)))
        body=bpy.data.meshes.new('touching closed solids');bm.to_mesh(body);bm.free()
        obj=bpy.data.objects.new('touching closed solids',body);bpy.context.scene.collection.objects.link(obj)
        bm=bmesh.new();verts=bmesh.ops.create_cube(bm,size=1)['verts'];bmesh.ops.translate(bm,verts=verts,vec=Vector((0,0,2)))
        tool_mesh=bpy.data.meshes.new('test socket');bm.to_mesh(tool_mesh);bm.free()
        tool=bpy.data.objects.new('test socket',tool_mesh);bpy.context.scene.collection.objects.link(tool)
        output=None;clean=None
        try:
            before=connectors.fingerprint(body,topology=True);self.assertEqual(geo.mesh_metrics(body)['nonmanifold'],0)
            clean=geo.boolean_ready(body);self.assertGreater(geo.mesh_metrics(clean)['nonmanifold'],0)
            output=workflow.boolean_result(obj,tool,bpy.context,'DIFFERENCE')
            self.assertEqual(geo.mesh_metrics(output)['nonmanifold'],0)
            self.assertEqual(obj.data,body);self.assertEqual(connectors.fingerprint(body,topology=True),before)
        finally:
            if output:bpy.data.meshes.remove(output)
            if clean:bpy.data.meshes.remove(clean)
            bpy.data.objects.remove(tool,do_unlink=True);bpy.data.objects.remove(obj,do_unlink=True)
            bpy.data.meshes.remove(tool_mesh);bpy.data.meshes.remove(body)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SpatialCaps))
(ROOT/'test_results'/'spatial_caps.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Spatial cap checks failed')
