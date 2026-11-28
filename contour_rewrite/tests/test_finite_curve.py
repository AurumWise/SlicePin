"""Finite stroke, full depth, faithful drawing and lightweight previews."""
import sys,json,math,time,unittest
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace as NS
from unittest.mock import Mock
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
import contour_tools
from contour_tools import previews,workflow,geometry as geo,connectors,projections,projectedcuts,capture
from finite_curve_fixture import letter_sha
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


class FiniteCurve(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.owner_id='';self.s.active=-1
        self.s.mode='CURVE';self.s.cut_mode='LINE';self.s.connector_enabled=False;self.s.connector_auto_size=True
        self.source=bpy.data.objects.new('Letter Sha',letter_sha());bpy.context.scene.collection.objects.link(self.source)
        self.s.source=self.source;bpy.context.view_layer.objects.active=self.source;self.source.select_set(True)
        bpy.context.view_layer.update()
        self.before=connectors.fingerprint(self.source.data,topology=True)

    def curve(self,points=None,style='LINE',perspective=False,pin=False):
        self.s.mode='CURVE';self.s.cut_mode=style;self.s.connector_enabled=pin
        points=points or [Vector((-3,0,0)),Vector((0,1,0)),Vector((3,0,0))]
        return previews.create_projected(bpy.context,self.s,points,Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)),perspective)

    def check_middle_only(self,parts):
        self.assertEqual(len(parts),2)
        small=min(parts,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        self.assertGreaterEqual(min(v.co.x for v in small.data.vertices),-1.5001)
        self.assertLessEqual(max(v.co.x for v in small.data.vertices),1.5001)
        self.assertGreater(min(v.co.y for v in small.data.vertices),-2.)
        for o in parts:self.assertEqual(geo.mesh_metrics(o.data)['nonmanifold'],0)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),geo.mesh_metrics(self.source.data)['volume'],delta=.005)
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),self.before)

    def test_01_straight_short_curve_cuts_only_middle_stem(self):
        self.curve([Vector((-3,0,0)),Vector((3,0,0))])
        parts=workflow.build(bpy.context,self.s);self.check_middle_only(parts)
        self.assertAlmostEqual(min(geo.mesh_metrics(o.data)['volume'] for o in parts),96,places=4)

    def test_02_bent_short_curve_cuts_only_middle_stem(self):
        self.curve();self.check_middle_only(workflow.build(bpy.context,self.s))

    def test_03_polygon_mode_also_stays_on_middle_stem(self):
        self.curve(style='POLYGONS');self.check_middle_only(workflow.build(bpy.context,self.s))

    def test_04_perspective_stays_on_middle_stem(self):
        self.curve(perspective=True);self.check_middle_only(workflow.build(bpy.context,self.s))

    def test_05_preview_is_finite_and_spans_entire_depth(self):
        item=self.curve(style='POLYGONS');points=[v.co for v in item.surface.data.vertices]
        self.assertGreaterEqual(min(v.x for v in points),-3.0001);self.assertLessEqual(max(v.x for v in points),3.0001)
        self.assertLess(min(v.z for v in points),-2);self.assertGreater(max(v.z for v in points),2)
        self.assertFalse(item.helper.data.splines[0].use_cyclic_u)
        self.assertFalse(item.surface.get('contour_polygon_patch'))

    def test_06_drawing_and_refresh_never_intersect_or_fingerprint_source(self):
        with (patch('contour_tools.polygoncuts.preview',side_effect=AssertionError('expensive preview')),
              patch.object(geo,'surface_graph',side_effect=AssertionError('expensive skin graph'))):
            item=self.curve(style='POLYGONS')
            with patch.object(connectors,'fingerprint',side_effect=AssertionError('source hashed in UI timer')):
                previews.refresh_item(bpy.context,item)
        self.assertIsNotNone(item.surface)

    def test_07_short_bend_is_not_lost_by_fixed_stride(self):
        points=[Vector((-3+6*i/124,2.5 if i==17 else .1,0)) for i in range(125)]
        item=self.curve(points)
        raw=workflow.outlines_world(item)
        self.assertTrue(any((p-points[17]).length<1e-5 for p in raw))
        reduced=projections.simplify_stroke(raw,.02)
        error=max(min(geo.segment_distance(p,a,b) for a,b in zip(reduced,reduced[1:])) for p in points)
        self.assertLessEqual(error,.02001)

    def test_08_ending_inside_model_reports_error_and_keeps_curve_and_source(self):
        item=self.curve([Vector((-.5,0,0)),Vector((0,.2,0)),Vector((.5,0,0))])
        with self.assertRaisesRegex(geo.GeometryError,'обрывается внутри модели'):
            workflow.build(bpy.context,self.s)
        self.assertEqual(len(self.s.outlines),1);self.assertEqual(self.s.outlines[0].uid,item.uid)
        self.assertTrue(item.helper and item.surface)
        self.assertEqual(connectors.fingerprint(self.source.data,topology=True),self.before)

    def test_09_curve_matches_drawn_seam_at_front_and_back(self):
        item=self.curve();field=projectedcuts.Curtain(item,self.source)
        parts=workflow.build(bpy.context,self.s)
        a={tuple(round(x,5) for x in v.co) for v in parts[0].data.vertices}
        shared=[Vector(p) for p in a.intersection(tuple(round(x,5) for x in v.co) for v in parts[1].data.vertices)]
        self.assertTrue(shared)
        self.assertAlmostEqual(min(p.z for p in shared),-2,places=4)
        self.assertAlmostEqual(max(p.z for p in shared),2,places=4)
        for p in shared:
            q=field.screen(p)
            self.assertLess(min(geo.segment_distance(q,a,b) for a,b in zip(field.path,field.path[1:])),1e-4)
        def face_key(obj,face):return frozenset(tuple(round(x,5) for x in obj.data.vertices[i].co) for i in face.vertices)
        other_faces={face_key(parts[1],f) for f in parts[1].data.polygons}
        # Skin ears can have only seam vertices without being contact faces.
        # Actual contact triangles are present on both closed results.
        cap_faces=[f for f in parts[0].data.polygons if face_key(parts[0],f) in other_faces]
        self.assertTrue(cap_faces)
        for face in cap_faces:
            q=field.screen(sum((parts[0].data.vertices[i].co for i in face.vertices),Vector())/len(face.vertices))
            self.assertLess(min(geo.segment_distance(q,a,b) for a,b in zip(field.path,field.path[1:])),1e-4)

    def test_10_pin_joins_only_the_two_parts_of_middle_cut(self):
        self.curve(pin=True);parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        for part in parts:self.assertEqual(geo.mesh_metrics(part.data)['nonmanifold'],0)
        pin=self.s.outlines[0].pins[0]
        self.assertLess(abs(connectors.world_matrix(pin.preview).translation.x),1.5)

    def test_11_folded_curve_uses_unrolled_section_not_flat_fill(self):
        # A U-shaped sheet with ends outside a sphere, still one open stroke.
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=10)
        bm.to_mesh(self.source.data);bm.free();bpy.context.view_layer.update()
        points=[Vector((-12,6,0)),Vector((-6,-3,0)),Vector((0,-6,0)),Vector((6,-3,0)),Vector((12,6,0))]
        self.curve(points);parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),geo.mesh_metrics(self.source.data)['volume'],delta=.005)

    def test_12_projection_from_another_axis(self):
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20);bm.to_mesh(self.source.data);bm.free()
        bpy.context.view_layer.update()
        item=previews.create_projected(bpy.context,self.s,[Vector((0,-15,0)),Vector((0,0,3)),Vector((0,15,0))],
            Vector((-1,0,0)),Vector((0,1,0)),Vector((0,0,1)),Vector((40,0,0)))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),8000,places=3)

    def test_13_curve_keeps_working_after_source_transform(self):
        self.source.location=(13,-8,4);self.source.scale=(-1.5,.8,2)
        bpy.context.view_layer.update()
        points=[self.source.matrix_world@p for p in [Vector((-3,0,0)),Vector((0,1,0)),Vector((3,0,0))]]
        self.curve(points);parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        expected=geo.mesh_metrics(self.source.data)['volume']*abs(self.source.matrix_world.determinant())
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),expected,delta=.005)

    def test_14_ctrl_drag_moves_projected_point_without_adding_one(self):
        session=NS(command=None,down=False,drag_target=None,live=None,projected=True,editing=False,
            method='POLYLINE',mode='CURVE',points=[Vector((-3,0,0)),Vector((0,1,0))],completed=[],scale=35,
            region=NS(x=0,y=0,width=1000,height=1000),rv3d=None,
            area=NS(regions=[],tag_redraw=Mock()),refresh_live=Mock())
        session.hit=Mock(return_value=Vector((-2.5,.5,0)))
        event=NS(type='LEFTMOUSE',value='PRESS',mouse_x=100,mouse_y=100,ctrl=True)
        with patch.object(capture.view3d_utils,'location_3d_to_region_2d',return_value=Vector((100,100))):
            capture.CT_OT_draw.modal(session,NS(preferences=NS(system=NS(ui_scale=1))),event)
        self.assertIsNotNone(session.drag_target)
        capture.CT_OT_draw.modal(session,NS(),NS(type='MOUSEMOVE',value='NOTHING'))
        self.assertEqual(session.points[0],Vector((-2.5,.5,0)));self.assertEqual(len(session.points),2)
        capture.CT_OT_draw.modal(session,NS(),NS(type='LEFTMOUSE',value='RELEASE'))
        self.assertIsNone(session.drag_target)

    def test_15_projected_hit_accepts_empty_gap_without_skin_raycast(self):
        session=NS(projected=True,region=NS(x=0,y=0,width=1000,height=1000),rv3d=NS(is_perspective=False),
                   direction=Vector((0,0,-1)),reference=Vector((0,0,0)))
        with (patch.object(capture.view3d_utils,'region_2d_to_origin_3d',return_value=Vector((3,5,100))),
              patch.object(capture.view3d_utils,'region_2d_to_vector_3d',return_value=Vector((0,0,-1)))):
            p=capture.CT_OT_draw.hit(session,NS(mouse_x=100,mouse_y=100),True)
        self.assertEqual(p,Vector((3,5,0)))


result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(FiniteCurve))
(ROOT/'test_results'/'finite_curve.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Finite curve checks failed')
