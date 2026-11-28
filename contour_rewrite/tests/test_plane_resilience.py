"""Scanned meshes: uncut loose shells and conservative Boolean validation."""
import sys,json,unittest
from pathlib import Path
from unittest.mock import patch
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'tests'))
import contour_tools
from contour_tools import previews,workflow,geometry as geo,connectors
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

def cube(size=20,offset=(0,0,0)):
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=size)
    for v in bm.verts:v.co+=Vector(offset)
    mesh=bpy.data.meshes.new('resilience fixture');bm.to_mesh(mesh);bm.free();return mesh

class Resilience(unittest.TestCase):
    def setUp(self):
        for o in list(bpy.data.objects):bpy.data.objects.remove(o,do_unlink=True)
        self.s=bpy.context.scene.contour_settings
        self.s.source=None;self.s.outlines.clear();self.s.saved_plans.clear();self.s.active=-1
        self.s.mode='PLANE';self.s.surface_cut_mode='LINE';self.s.gap_mm=0;self.s.connector_enabled=False
        self.source=bpy.data.objects.new('resilience source',cube());bpy.context.scene.collection.objects.link(self.source)
        self.s.source=self.source;bpy.context.view_layer.objects.active=self.source;bpy.context.view_layer.update()

    def stroke(self,kind='PLANE',points=None):
        self.s.mode=kind
        return previews.create_projected(bpy.context,self.s,points or [Vector((-15,0,0)),Vector((15,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))

    def islands(self,count):
        bm=bmesh.new();bm.from_mesh(self.source.data)
        for i in range(count):
            verts=bmesh.ops.create_cube(bm,size=.3)['verts']
            for v in verts:v.co+=Vector((30+i,0,0))
        bm.to_mesh(self.source.data);bm.free();bpy.context.view_layer.update()

    def test_01_many_uncut_islands_stay_in_main_body(self):
        self.islands(24);before=connectors.fingerprint(self.source.data,topology=True)
        self.stroke();parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(p.data)['nonmanifold']==0 for p in parts))
        self.assertAlmostEqual(sum(geo.mesh_metrics(p.data)['volume'] for p in parts),8000+24*.3**3,places=3)
        self.assertTrue(any(connectors.inside(geo.mesh_bvh(p.data),Vector((30,.05,.05)),1e-6) for p in parts))
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),before)

    def test_02_curve_also_preserves_uncut_islands(self):
        self.islands(12)
        self.stroke('CURVE',[Vector((-15,0,0)),Vector((0,2,0)),Vector((15,0,0))])
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertAlmostEqual(sum(geo.mesh_metrics(p.data)['volume'] for p in parts),8000+12*.3**3,places=3)

    def test_03_plane_uses_native_intersection(self):
        self.stroke()
        with patch('contour_tools.linecuts.EmbeddedSkin',side_effect=AssertionError('Full Python skin embedding used for a plane')):
            self.assertEqual(len(workflow.build(bpy.context,self.s)),2)

    def test_04_tangent_plane_does_not_split_the_skin(self):
        before=connectors.fingerprint(self.source.data,topology=True)
        with self.assertRaises(geo.GeometryError):
            self.stroke(points=[Vector((-15,10,0)),Vector((15,10,0))])
            workflow.build(bpy.context,self.s)
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),before)

    def test_05_plane_through_original_edges_closes_both_halves(self):
        self.stroke(points=[Vector((-15,15,0)),Vector((15,-15,0))])
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(p.data)['nonmanifold']==0 for p in parts))
        self.assertAlmostEqual(sum(geo.mesh_metrics(p.data)['volume'] for p in parts),8000,places=3)

    def test_06_local_validation_rejects_an_unchanged_union(self):
        tool=cube(4,(0,0,10));before=geo.mesh_metrics(self.source.data)
        self.assertFalse(workflow.local_boolean_valid(self.source.data,tool,self.source.data,'UNION',before,before,geo.mesh_metrics(tool)['volume']))

    def test_07_local_validation_rejects_an_unchanged_socket(self):
        tool=cube(4,(0,0,10));before=geo.mesh_metrics(self.source.data)
        self.assertFalse(workflow.local_boolean_valid(self.source.data,tool,self.source.data,'DIFFERENCE',before,before,geo.mesh_metrics(tool)['volume']))

    def test_08_local_validation_accepts_a_real_union_and_socket(self):
        tool_mesh=cube(4,(0,0,10));tool=bpy.data.objects.new('tool',tool_mesh);bpy.context.scene.collection.objects.link(tool)
        before=geo.mesh_metrics(self.source.data);volume=geo.mesh_metrics(tool_mesh)['volume']
        for operation in ('UNION','DIFFERENCE'):
            result=workflow.boolean_result(self.source,tool,bpy.context,operation)
            self.assertTrue(workflow.local_boolean_valid(self.source.data,tool_mesh,result,operation,before,geo.mesh_metrics(result),volume))

    def test_09_local_validation_cannot_accept_large_volume_loss(self):
        tool=cube(1);before=geo.mesh_metrics(self.source.data);after=dict(before,volume=0)
        self.assertFalse(workflow.local_boolean_valid(self.source.data,tool,self.source.data,'UNION',before,after,1))

    def test_10_island_host_uses_geometry_not_triangulation_density(self):
        from finite_curve_fixture import letter_sha
        self.source.data=letter_sha();self.islands(8)
        self.s.surface_cut_mode='POLYGONS'
        self.stroke(points=[Vector((-3,0,0)),Vector((3,0,0))])
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        small=min(parts,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        self.assertGreaterEqual(min(v.co.x for v in small.data.vertices),-1.5001)
        self.assertLessEqual(max(v.co.x for v in small.data.vertices),1.5001)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Resilience))
(ROOT/'test_results'/'plane_resilience.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Plane resilience tests failed')
