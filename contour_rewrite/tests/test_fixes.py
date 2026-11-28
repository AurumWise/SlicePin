"""Regression checks for the reported shell, editing, pin and pocket failures."""
import sys,math,unittest,json
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,workflow,geometry as geo,previews,anchors,connectors
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

def source(size=20,offset=(0,0,0)):
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=size)
    for v in bm.verts:v.co+=Vector(offset)
    mesh=bpy.data.meshes.new('block');bm.to_mesh(mesh);bm.free()
    obj=bpy.data.objects.new('block',mesh);bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.objects.active=obj;obj.select_set(True);bpy.context.view_layer.update()
    return obj

def loop(x=0,z=10):return [Vector((x+a,b,z)) for a,b in [(-3,-3),(3,-3),(3,3),(-3,3)]]

def plane(settings,size=20):
    settings.source=source(size)
    settings.mode='PLANE'
    return previews.create_projected(bpy.context,settings,[Vector((-size,0,0)),Vector((size,0,0))],
        Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,size*3)))

class Fixes(unittest.TestCase):
    def setUp(self):
        if bpy.context.mode!='OBJECT':bpy.ops.object.mode_set(mode='OBJECT')
        anchors.EDITING=None
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings
        self.s.outlines.clear();self.s.source=None;self.s.owner_id='';self.s.active=0
        self.s.connector_enabled=True;self.s.connector_auto_size=True
        self.s.depth_mm=2;self.s.clearance_mm=.15;self.s.bottom_gap_mm=.15
    def test_01_pin_scales_with_section(self):
        item=plane(self.s,20);small=item.pins[0].width_mm
        self.setUp()
        item=plane(self.s,80);large=item.pins[0].width_mm
        self.assertAlmostEqual(large/small,4,places=3)
        self.assertAlmostEqual(connectors.world_matrix(item.pins[0].preview).translation.length,0,delta=.2)
        self.assertEqual(len(workflow.build(bpy.context,self.s)),2)
    def test_02_material_center_not_empty_bbox(self):
        self.s.source=source(20,(35,0,0))
        bm=bmesh.new();bm.from_mesh(self.s.source.data)
        extra=bmesh.ops.create_cube(bm,size=4)['verts']
        for v in extra:v.co.x-=35
        bm.to_mesh(self.s.source.data);bm.free();bpy.context.view_layer.update()
        self.s.mode='PLANE'
        item=previews.create_projected(bpy.context,self.s,[Vector((-50,0,0)),Vector((60,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,100)))
        center=connectors.world_matrix(item.pins[0].preview).translation
        self.assertAlmostEqual(center.x,35,delta=.4)
    def test_03_surface_centroid_ignores_point_density(self):
        self.s.source=source();self.s.mode='SURFACE'
        points=loop()
        points[1:1]=[Vector((-3+i*.06,-3,10)) for i in range(1,100)]
        item=actions.add_outline(bpy.context,self.s,points)
        center=connectors.world_matrix(item.pins[0].preview).translation
        self.assertAlmostEqual(center.x,0,places=3);self.assertAlmostEqual(center.y,0,places=3)
    def test_04_escaped_cage_and_coarse_face(self):
        self.s.source=source();self.s.mode='SURFACE';self.s.connector_enabled=False
        item=actions.add_outline(bpy.context,self.s,loop(z=15))
        self.assertTrue(all(abs(p.co.z-10)<1e-5 for p in item.helper.data.splines[0].points))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
    def test_05_finish_edit_returns_object_mode(self):
        self.s.source=source();self.s.mode='GROOVE'
        item=actions.add_outline(bpy.context,self.s,loop())
        bpy.ops.contour.edit_outline()
        self.assertEqual(bpy.context.mode,'EDIT_CURVE')
        self.assertEqual(bpy.ops.contour.edit_outline(),{'FINISHED'})
        self.assertEqual(bpy.context.mode,'OBJECT')
        bpy.ops.contour.edit_outline()
        self.assertEqual(bpy.ops.contour.finish_edit(),{'FINISHED'})
        self.assertEqual(bpy.context.mode,'OBJECT')
        bpy.ops.contour.edit_outline();bpy.ops.object.mode_set(mode='OBJECT')
        anchors.tick(bpy.context)
        self.assertIsNone(anchors.EDITING)
    def test_06_two_pockets_and_no_insert_collision(self):
        self.s.source=source(30);self.s.mode='GROOVE'
        actions.add_outline(bpy.context,self.s,loop(-6,15))
        actions.add_outline(bpy.context,self.s,loop(6,15))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),3)
        self.assertEqual(sum(bool(o.get('contour_is_insert')) for o in parts),2)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
        body=next(o for o in parts if not o.get('contour_is_insert'))
        for insert in (o for o in parts if o.get('contour_is_insert')):
            intersection=workflow.boolean_result(body,insert,bpy.context,'INTERSECT',strict=False)
            self.assertAlmostEqual(geo.mesh_metrics(intersection)['volume'],0,places=4)
            bpy.data.meshes.remove(intersection)
        bpy.ops.contour.toggle_inserts()
        self.assertTrue(all(o.hide_get() for o in parts if o.get('contour_is_insert')))
    def test_07_thin_pocket_rejected(self):
        self.s.source=source();self.s.mode='GROOVE'
        actions.add_outline(bpy.context,self.s,loop())
        self.s.outlines[0].depth_mm=20
        with self.assertRaisesRegex(geo.GeometryError,'стенку'):workflow.build(bpy.context,self.s)
    def test_08_manual_pin_preserved(self):
        item=plane(self.s)
        pin=item.pins[0];pin.width_mm=2;pin.length_mm=4
        self.assertFalse(pin.auto_size)
        workflow.build(bpy.context,self.s)
        self.assertAlmostEqual(pin.width_mm,2)
        self.assertAlmostEqual(pin.length_mm,4)

suite=unittest.defaultTestLoader.loadTestsFromTestCase(Fixes)
result=unittest.TextTestRunner(verbosity=2).run(suite)
(ROOT/'test_results'/'fixes_0_3.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}),encoding='utf-8')
if not result.wasSuccessful():raise RuntimeError('Reported failures regression checks failed')
