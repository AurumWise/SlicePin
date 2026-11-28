"""Both cut styles must change actual geometry in all four tools."""
import sys,math,json,unittest
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,workflow,geometry as geo,previews,data,pockets
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class AllModes(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.active=-1;self.s.owner_id=''
        self.s.mode='PLANE';self.s.connector_enabled=False;self.s.connector_auto_size=True;self.s.gap_mm=0
        self.s.property_unset('surface_cut_mode')
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=10)
        mesh=bpy.data.meshes.new('all tools sphere');bm.to_mesh(mesh);bm.free()
        self.obj=bpy.data.objects.new('all tools sphere',mesh);bpy.context.scene.collection.objects.link(self.obj)
        self.s.source=self.obj;bpy.context.view_layer.objects.active=self.obj;self.obj.select_set(True);bpy.context.view_layer.update()
    def projected(self,kind,style,pin=False):
        self.s.mode=kind;self.s.cut_mode=style;self.s.connector_enabled=pin
        points=[Vector((-15,0,0)),Vector((15,0,0))] if kind=='PLANE' else [Vector((-15,-1,0)),Vector((-5,2,0)),Vector((5,-2,0)),Vector((15,1,0))]
        item=previews.create_projected(bpy.context,self.s,points,Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        if kind=='PLANE':item.helper.location.y=.63;bpy.context.view_layer.update();previews.refresh_item(bpy.context,item)
        return item
    def check_parts(self,parts,pin=False):
        self.assertEqual(len(parts),2)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
        if not pin:
            expected=geo.mesh_metrics(self.obj.data)['volume']
            tolerance=expected*2e-5 if self.s.mode=='SURFACE' else .01
            self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),expected,delta=tolerance)
    def test_01_plane_line_and_polygons_differ(self):
        item=self.projected('PLANE','LINE');parts=workflow.build(bpy.context,self.s);self.check_parts(parts)
        exact=[set(tuple(round(x,4) for x in v.co) for v in p.data.vertices) for p in parts]
        self.s.cut_mode='POLYGONS';self.assertEqual(data.effective_cut_mode(item),'POLYGONS')
        self.assertTrue(item.surface);self.assertFalse(item.surface.get('contour_polygon_patch'))
        parts=workflow.build(bpy.context,self.s);self.check_parts(parts)
        rough=[set(tuple(round(x,4) for x in v.co) for v in p.data.vertices) for p in parts]
        self.assertNotEqual(exact,rough)
    def test_02_curve_line_and_polygons_differ(self):
        item=self.projected('CURVE','LINE');parts=workflow.build(bpy.context,self.s);self.check_parts(parts)
        exact=sum(len(p.data.vertices) for p in parts)
        self.s.cut_mode='POLYGONS';self.assertFalse(item.surface_error)
        parts=workflow.build(bpy.context,self.s);self.check_parts(parts)
        self.assertNotEqual(exact,sum(len(p.data.vertices) for p in parts))
    def test_03_groove_line_and_polygons_differ(self):
        self.s.mode='GROOVE';self.s.cut_mode='LINE'
        loop=[Vector((6*math.cos(i*math.tau/19),6*math.sin(i*math.tau/19),8)) for i in range(19)]
        item=actions.add_outline(bpy.context,self.s,loop)
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2)
        a=next(p for p in parts if p.get('contour_is_insert'));volume=geo.mesh_metrics(a.data)['volume']
        self.s.cut_mode='POLYGONS';self.assertEqual(item.surface_cut_mode,'POLYGONS')
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2)
        b=next(p for p in parts if p.get('contour_is_insert'));self.assertGreater(abs(geo.mesh_metrics(b.data)['volume']-volume),.01)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
    def test_04_surface_selector_updates_selected_and_new(self):
        self.s.mode='SURFACE';self.s.cut_mode='LINE'
        loop=[Vector((10*math.cos(i*math.tau/21),10*math.sin(i*math.tau/21),0)) for i in range(21)]
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.assertEqual(item.surface_cut_mode,'LINE');self.s.cut_mode='POLYGONS'
        self.assertEqual(item.surface_cut_mode,'POLYGONS');self.assertEqual(data.new_cut_mode(self.s),'POLYGONS')
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_05_polygon_plane_with_pin(self):
        self.projected('PLANE','POLYGONS',True);self.check_parts(workflow.build(bpy.context,self.s),True)
    def test_06_polygon_curve_with_pin(self):
        self.projected('CURVE','POLYGONS',True);self.check_parts(workflow.build(bpy.context,self.s),True)
    def test_07_tool_switch_uses_matching_contour(self):
        plane=self.projected('PLANE','LINE')
        curve=self.projected('CURVE','POLYGONS')
        bpy.ops.contour.choose_tool(tool='PLANE');self.assertEqual(data.active_outline(self.s),plane);self.assertEqual(self.s.cut_mode,'LINE')
        bpy.ops.contour.choose_tool(tool='GROOVE');self.assertIsNone(data.active_outline(self.s));self.s.cut_mode='LINE'
        self.assertEqual(plane.surface_cut_mode,'LINE');self.assertEqual(curve.surface_cut_mode,'POLYGONS')
        self.s.active=1;self.assertEqual(self.s.mode,'CURVE');self.assertEqual(self.s.cut_mode,'POLYGONS')
    def test_08_legacy_defaults(self):
        item=self.s.outlines.add();item.kind='PLANE'
        self.assertEqual(data.effective_cut_mode(item),'LINE')
        item.kind='CURVE';self.assertEqual(data.effective_cut_mode(item),'LINE')
        item.kind='SURFACE';self.assertEqual(data.effective_cut_mode(item),'POLYGONS')
        item.kind='GROOVE';self.assertEqual(data.effective_cut_mode(item),'POLYGONS')
    def test_09_two_polygon_planes(self):
        self.projected('PLANE','POLYGONS')
        previews.create_projected(bpy.context,self.s,[Vector((.37,-15,0)),Vector((.37,15,0))],Vector((0,0,-1)),Vector((0,1,0)),Vector((1,0,0)),Vector((0,0,40)))
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),4)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),geo.mesh_metrics(self.obj.data)['volume'],delta=.02)
    def test_10_perspective_polygon_curve(self):
        self.s.mode='CURVE';self.s.cut_mode='POLYGONS'
        item=previews.create_projected(bpy.context,self.s,[Vector((-15,-1,0)),Vector((-5,1,0)),Vector((5,-1,0)),Vector((15,1,0))],Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)),True)
        self.assertFalse(item.surface_error);self.check_parts(workflow.build(bpy.context,self.s))
    def test_11_wrapped_line_pocket(self):
        self.s.mode='GROOVE';self.s.cut_mode='LINE';self.s.depth_mm=1.5;self.s.floor_mm=.5
        item=actions.add_outline(bpy.context,self.s,[Vector((0,10*math.cos(i*math.tau/48),10*math.sin(i*math.tau/48))) for i in range(48)])
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
        body=next(p for p in parts if not p.get('contour_is_insert'));insert=next(p for p in parts if p.get('contour_is_insert'))
        common=workflow.boolean_result(body,insert,bpy.context,'INTERSECT',strict=False)
        try:self.assertLess(geo.mesh_metrics(common)['volume'],.001)
        finally:bpy.data.meshes.remove(common)
    def test_12_coarse_cube_polygon_plane(self):
        bpy.data.objects.remove(self.obj,do_unlink=True)
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=20)
        mesh=bpy.data.meshes.new('coarse cube');bm.to_mesh(mesh);bm.free()
        self.obj=bpy.data.objects.new('coarse cube',mesh);bpy.context.scene.collection.objects.link(self.obj)
        self.s.source=self.obj;bpy.context.view_layer.update()
        self.projected('PLANE','POLYGONS');self.check_parts(workflow.build(bpy.context,self.s))

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(AllModes))
(ROOT/'test_results'/'all_modes.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Universal cut-mode checks failed')
