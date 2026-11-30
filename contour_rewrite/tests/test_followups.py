import sys,math,unittest,json
from pathlib import Path
from types import SimpleNamespace
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,connectors,workflow,geometry as geo,pockets,projections,sections,capture
from contour_tools.deform import displace
from contour_tools.picking import set_region
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class Followups(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.owner_id='';self.s.active=0
        self.s.mode='SURFACE';self.s.connector_enabled=True;self.s.connector_auto_size=True
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=48,v_segments=24,radius=10)
        mesh=bpy.data.meshes.new('light followup sphere');bm.to_mesh(mesh);bm.free()
        source=bpy.data.objects.new('light followup sphere',mesh);bpy.context.scene.collection.objects.link(source)
        self.s.source=source;bpy.context.view_layer.objects.active=source;source.select_set(True);bpy.context.view_layer.update()
    def outline(self):
        return actions.add_outline(bpy.context,self.s,[Vector((10*math.cos(i*math.tau/32),10*math.sin(i*math.tau/32),0)) for i in range(32)])
    def test_01_origin_follows_cap_without_resetting_rotation_or_scale(self):
        item=self.outline();obj=caps.prepare(bpy.context,item);pin=item.pins[0]
        pin.preview.rotation_euler.rotate_axis('X',.12);pin.preview.rotation_euler.rotate_axis('Z',.2)
        pin.preview.scale=(1.1,.9,1.05);bpy.context.view_layer.update()
        before=connectors.world_matrix(pin.preview).copy();profile=connectors.fingerprint(pin.preview.data)
        original=[v.co.copy() for v in obj.data.vertices]
        weights=[max(0,1-(p.x*p.x+p.y*p.y)/100)**2 for p in original]
        displace(obj.data,obj['contour_boundary_count'],original,weights,Vector((0,0,1)),1.25)
        connectors.attach_pin_centers(bpy.context,item)
        after=connectors.world_matrix(pin.preview)
        self.assertGreater(after.translation.z,.8)
        self.assertLess(max(abs(before[i][j]-after[i][j]) for i in range(3) for j in range(3)),1e-5)
        self.assertEqual(connectors.fingerprint(pin.preview.data),profile)
        self.assertLess(geo.mesh_bvh(obj.data).find_nearest(after.translation)[3],1e-4)
    def test_02_build_keeps_pin_on_deformed_cap(self):
        item=self.outline();obj=caps.prepare(bpy.context,item)
        original=[v.co.copy() for v in obj.data.vertices]
        weights=[max(0,1-(p.x*p.x+p.y*p.y)/100)**2 for p in original]
        displace(obj.data,obj['contour_boundary_count'],original,weights,Vector((0,0,1)),1)
        connectors.attach_pin_centers(bpy.context,item)
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        center=connectors.world_matrix(item.pins[0].preview).translation
        self.assertLess(geo.mesh_bvh(obj.data).find_nearest(center)[3],1e-4)
        for body in parts:self.assertEqual(geo.mesh_metrics(body.data)['nonmanifold'],0)
    def test_03_fit_cache_invalidates_when_plane_changes(self):
        self.s.mode='PLANE'
        from contour_tools.previews import create_projected
        item=create_projected(bpy.context,self.s,[Vector((-15,0,0)),Vector((15,0,0))],Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        original=sections.dimensions;calls=[]
        def counted(*args,**kwargs):calls.append(1);return original(*args,**kwargs)
        sections.dimensions=counted
        try:
            connectors.fit_pin(bpy.context,item,item.pins[0]);connectors.fit_pin(bpy.context,item,item.pins[0])
            self.assertEqual(len(calls),0)
            item.helper.location.z+=.5;bpy.context.view_layer.update()
            connectors.fit_pin(bpy.context,item,item.pins[0]);self.assertEqual(len(calls),1)
        finally:sections.dimensions=original
    def test_04_curve_simplification_respects_tolerance(self):
        points=[Vector((-13+26*i/624,2*math.sin(i/624*math.pi*3),0)) for i in range(625)]
        reduced=projections.simplify_stroke(points,.02)
        self.assertLess(len(reduced),100);self.assertEqual(reduced[0],points[0]);self.assertEqual(reduced[-1],points[-1])
        error=max(min(geo.segment_distance(p,a,b) for a,b in zip(reduced,reduced[1:])) for p in points)
        self.assertLessEqual(error,.020001)
    def test_05_click_selects_either_region_and_marker_is_not_exported(self):
        self.s.mode='GROOVE'
        loop=[Vector((6*math.cos(i*math.tau/32),6*math.sin(i*math.tau/32),8)) for i in range(32)]
        item=actions.add_outline(bpy.context,self.s,loop)
        bm,routes,groups=geo.surface_graph(self.s.source.data,[workflow.outlines_world(item)])
        try:
            top,_=pockets.region_group(bm,routes,groups,Vector((0,0,10)))
            bottom,_=pockets.region_group(bm,routes,groups,Vector((0,0,-10)))
            self.assertFalse(top.intersection(bottom));self.assertLess(len(top),len(bottom))
        finally:bm.free()
        set_region(bpy.context,item,Vector((0,0,10)))
        self.assertTrue(item.pocket_seed_set);self.assertIsNotNone(item.pocket_marker)
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2);self.assertTrue(item.pocket_marker.hide_get())
        self.assertNotIn(item.pocket_marker,workflow.results(self.s))
        changed=list(loop);changed[0]*=.99
        capture.replace_points(item,changed)
        self.assertFalse(item.pocket_seed_set);self.assertIsNone(item.pocket_marker)
    def test_06_failed_surface_keeps_sketch_and_can_be_repaired(self):
        z=math.sqrt(68)
        bad=[Vector((x,y,z)) for x,y in [(-4,-4),(4,4),(-4,4),(4,-4)]]
        messages=[]
        session=SimpleNamespace(settings=self.s,points=bad,projected=False,editing=False,completed=[],total=1,
            scale=35,missed=False,down=False,report=lambda level,message:messages.append(message),cleanup=lambda **kwargs:None)
        self.assertEqual(capture.CT_OT_draw.finish(session,bpy.context),{'FINISHED'})
        self.assertEqual(len(self.s.outlines),1);item=self.s.outlines[0]
        self.assertIsNotNone(item.helper);self.assertTrue(item.surface_error)
        self.assertTrue(actions.CT_OT_build.poll(bpy.context))
        with self.assertRaises(geo.GeometryError):workflow.build(bpy.context,self.s)
        self.assertTrue(item.surface_error)
        self.assertEqual(workflow.results(self.s),[])
        valid=[Vector((x,y,z)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]]
        capture.replace_points(item,valid);caps.prepare(bpy.context,item)
        self.assertEqual(item.surface_error,'');self.assertTrue(actions.CT_OT_build.poll(bpy.context))
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Followups))
(ROOT/'test_results'/'followups.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Follow-up regression checks failed')
