"""Drawn planes must share finite-stroke behavior with curved curtains."""
import sys,json,unittest
from pathlib import Path
from unittest.mock import patch
import bpy
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
import contour_tools
from contour_tools import previews,workflow,geometry as geo,connectors,projections
from finite_curve_fixture import letter_sha
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class FinitePlane(unittest.TestCase):
    def setUp(self):
        for o in list(bpy.data.objects):bpy.data.objects.remove(o,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.source=None;self.s.outlines.clear();self.s.saved_plans.clear();self.s.active=-1
        self.s.mode='PLANE';self.s.surface_cut_mode='LINE';self.s.connector_enabled=False;self.s.gap_mm=0
        self.source=bpy.data.objects.new('Finite plane Sha',letter_sha());bpy.context.scene.collection.objects.link(self.source)
        self.s.source=self.source;bpy.context.view_layer.objects.active=self.source;bpy.context.view_layer.update()
        self.before=connectors.fingerprint(self.source.data,topology=True)

    def plane(self,style='LINE',perspective=False,pin=False,points=None):
        self.s.surface_cut_mode=style;self.s.connector_enabled=pin
        return previews.create_projected(bpy.context,self.s,points or [Vector((-3,0,0)),Vector((3,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)),perspective)

    def check(self,parts):
        self.assertEqual(len(parts),2)
        small=min(parts,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        self.assertGreaterEqual(min(v.co.x for v in small.data.vertices),-1.5001)
        self.assertLessEqual(max(v.co.x for v in small.data.vertices),1.5001)
        for p in parts:self.assertEqual(geo.mesh_metrics(p.data)['nonmanifold'],0)
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),self.before)

    def test_01_short_plane_cuts_only_central_stem(self):
        self.plane();parts=workflow.build(bpy.context,self.s);self.check(parts)
        self.assertAlmostEqual(min(geo.mesh_metrics(p.data)['volume'] for p in parts),96,places=4)

    def test_02_polygon_plane_also_stays_local(self):
        self.plane('POLYGONS');self.check(workflow.build(bpy.context,self.s))

    def test_03_preview_and_helper_stop_at_drawn_ends(self):
        item=self.plane()
        for obj in (item.helper,item.surface):
            ps=[projections.world_matrix(obj)@v.co for v in obj.data.vertices]
            self.assertGreaterEqual(min(p.x for p in ps),-3.0001);self.assertLessEqual(max(p.x for p in ps),3.0001)
            self.assertLess(min(p.z for p in ps),-2);self.assertGreater(max(p.z for p in ps),2)

    def test_04_perspective_is_bounded_by_endpoint_rays(self):
        self.plane(perspective=True);self.check(workflow.build(bpy.context,self.s))

    def test_05_endpoints_inside_model_keep_editable_plane(self):
        item=self.plane(points=[Vector((-.5,0,0)),Vector((.5,0,0))])
        with self.assertRaisesRegex(geo.GeometryError,'обрывается внутри модели'):workflow.build(bpy.context,self.s)
        self.assertTrue(item.helper and item.surface);self.assertEqual(len(self.s.outlines),1)
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),self.before)

    def test_06_pin_is_sized_and_centered_on_central_stem(self):
        item=self.plane(pin=True)
        pin=item.pins[0]
        self.assertLess(abs(connectors.world_matrix(pin.preview).translation.x),1.5)
        self.assertLess(pin.width_mm,3)
        self.check(workflow.build(bpy.context,self.s))

    def test_07_gap_never_nicks_neighboring_stems(self):
        self.s.gap_mm=.2;self.plane();parts=workflow.build(bpy.context,self.s);self.check(parts)
        original=geo.mesh_metrics(self.source.data)['volume']
        self.assertAlmostEqual(original-sum(geo.mesh_metrics(p.data)['volume'] for p in parts),2.4,places=3)
        trees=[geo.mesh_bvh(p.data) for p in parts]
        self.assertTrue(any(connectors.inside(t,Vector((6.5,0,0)),1e-5) for t in trees))
        self.assertFalse(any(connectors.inside(t,Vector((0,0,0)),1e-5) for t in trees))

    def test_08_refresh_has_no_source_graph_or_fingerprint(self):
        with (patch('contour_tools.polygoncuts.preview',side_effect=AssertionError('heavy preview')),
              patch.object(geo,'surface_graph',side_effect=AssertionError('heavy graph'))):
            item=self.plane('POLYGONS')
            with patch.object(connectors,'fingerprint',side_effect=AssertionError('heavy source hash')):
                previews.refresh_item(bpy.context,item)

    def test_09_saved_stroke_plane_needs_no_new_marker(self):
        item=self.plane();self.assertTrue(projections.finite_plane(item))
        self.assertTrue(len(item.points)>=2)
        # Old drawn planes already stored these points; no version flag needed.
        self.check(workflow.build(bpy.context,self.s))

    def test_10_plane_remains_straight_between_first_and_last_point(self):
        item=self.plane(points=[Vector((-3,0,0)),Vector((0,2,0)),Vector((3,0,0))])
        self.assertEqual(len(workflow.outlines_world(item)),2)
        self.assertTrue(all(abs(p.y)<1e-6 for p in workflow.outlines_world(item)))
        self.check(workflow.build(bpy.context,self.s))

    def test_11_plane_motion_moves_finite_bounds(self):
        item=self.plane();item.helper.location.y+=1;bpy.context.view_layer.update()
        previews.refresh_item(bpy.context,item)
        ps=workflow.outlines_world(item)
        self.assertAlmostEqual(ps[0].y,1,places=4);self.assertAlmostEqual(ps[-1].y,1,places=4)
        parts=workflow.build(bpy.context,self.s);self.check(parts)
        small=min(parts,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        self.assertAlmostEqual(min(v.co.y for v in small.data.vertices),1,places=4)

    def test_12_source_transform_keeps_finite_plane(self):
        self.source.location=(13,-8,4);self.source.scale=(-1.5,.8,2)
        bpy.context.view_layer.update()
        points=[self.source.matrix_world@Vector(p) for p in [(-3,0,0),(3,0,0)]]
        self.plane(points=points);parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(p.data)['nonmanifold']==0 for p in parts))
        small=min(parts,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        self.assertGreaterEqual(min(v.co.x for v in small.data.vertices),10.7499)
        self.assertLessEqual(max(v.co.x for v in small.data.vertices),15.2501)
        expected=geo.mesh_metrics(self.source.data)['volume']*abs(self.source.matrix_world.determinant())
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),expected,delta=.005)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(FinitePlane))
(ROOT/'test_results'/'finite_plane.json').write_text(json.dumps({'tests':result.testsRun,'errors':len(result.errors),'failures':len(result.failures)}))
if not result.wasSuccessful():raise RuntimeError('Finite plane tests failed')
