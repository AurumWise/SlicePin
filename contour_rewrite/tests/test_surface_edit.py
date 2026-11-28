import sys,math,unittest,json
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,geometry as geo,workflow,connectors
from contour_tools.deform import displace,clamp_stroke
from contour_tools.capture import replace_points
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class SurfaceEdit(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.owner_id=''
        self.s.mode='SURFACE';self.s.connector_enabled=False
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=64,v_segments=32,radius=10)
        mesh=bpy.data.meshes.new('sphere');bm.to_mesh(mesh);bm.free()
        source=bpy.data.objects.new('sphere',mesh);bpy.context.scene.collection.objects.link(source)
        self.s.source=source;bpy.context.view_layer.objects.active=source;source.select_set(True);bpy.context.view_layer.update()
        points=[Vector((10*math.cos(i*math.tau/40),10*math.sin(i*math.tau/40),0)) for i in range(40)]
        self.item=actions.add_outline(bpy.context,self.s,points)
    def test_01_deformed_patch_is_shared_by_both_parts(self):
        obj=caps.prepare(bpy.context,self.item);count=obj['contour_boundary_count']
        original=[v.co.copy() for v in obj.data.vertices]
        weights=[max(0,1-(p.x*p.x+p.y*p.y)/100)**2 for p in original]
        displace(obj.data,count,original,weights,Vector((0,0,1)),1.5)
        obj['contour_deformed']=True
        self.assertTrue(all((v.co-original[i]).length==0 for i,v in enumerate(obj.data.vertices[:count])))
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        volumes=[geo.mesh_metrics(o.data)['volume'] for o in parts]
        self.assertGreater(abs(volumes[0]-volumes[1]),50)
        self.assertAlmostEqual(sum(volumes),geo.mesh_metrics(self.s.source.data)['volume'],delta=.05)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
    def test_02_unchanged_line_keeps_deformation(self):
        obj=caps.prepare(bpy.context,self.item)
        points=workflow.outlines_world(self.item)
        self.assertFalse(replace_points(self.item,points))
        self.assertEqual(self.item.surface,obj)
        points[0]*=.99
        self.assertTrue(replace_points(self.item,points))
        self.assertIsNone(self.item.surface)
    def test_03_smoothing_keeps_boundary(self):
        obj=caps.prepare(bpy.context,self.item);count=obj['contour_boundary_count']
        original=[v.co.copy() for v in obj.data.vertices]
        obj.data.vertices[count].co.z=2
        caps.smooth(obj.data,count)
        self.assertLess(obj.data.vertices[count].co.z,2)
        for i in range(count):self.assertEqual(tuple(obj.data.vertices[i].co),tuple(original[i]))
    def test_04_pin_xyz_rotation_is_used(self):
        from contour_tools.previews import create_projected
        self.item.enabled=False;self.s.mode='PLANE';self.s.connector_enabled=True
        item=create_projected(bpy.context,self.s,[Vector((-15,0,0)),Vector((15,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        pin=item.pins[0];pin.preview.rotation_euler.rotate_axis('X',math.radians(5))
        pin.preview.rotation_euler.rotate_axis('Y',math.radians(7));pin.preview.rotation_euler.rotate_axis('Z',math.radians(13))
        bpy.context.view_layer.update();before=connectors.world_matrix(pin.preview).copy()
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2)
        after=connectors.world_matrix(pin.preview)
        self.assertLess(max(abs(before[i][j]-after[i][j]) for i in range(4) for j in range(4)),1e-5)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_05_outside_deformation_is_rejected(self):
        obj=caps.prepare(bpy.context,self.item);count=obj['contour_boundary_count']
        obj.data.vertices[count].co.z=99;obj['contour_deformed']=True
        with self.assertRaisesRegex(geo.GeometryError,'оболочку'):workflow.build(bpy.context,self.s)

    def test_06_smoothing_changes_rim_geometry(self):
        replace_points(self.item,[Vector((x,y,math.sqrt(100-x*x-y*y))) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]])
        self.item.surface_smoothing=0
        obj=caps.prepare(bpy.context,self.item);count=obj['contour_boundary_count']
        before=[v.co.copy() for v in obj.data.vertices[:count]]
        def roughness(points):return sum((points[i-1]-p*2+points[(i+1)%len(points)]).length for i,p in enumerate(points))
        self.assertEqual(bpy.ops.contour.contact_surface(action='SMOOTH'),{'FINISHED'})
        after=[v.co.copy() for v in self.item.surface.data.vertices[:count]]
        self.assertGreater(max((a-b).length for a,b in zip(before,after)),.01)
        self.assertLess(roughness(after),roughness(before))
        tree=geo.mesh_bvh(self.s.source.data)
        self.assertLess(max(tree.find_nearest(p)[3] for p in after),1e-4)

    def test_07_brush_limits_height_without_moving_rim(self):
        obj=caps.prepare(bpy.context,self.item);count=obj['contour_boundary_count']
        original=[v.co.copy() for v in obj.data.vertices]
        displace(obj.data,count,original,[1.]*len(original),Vector((0,0,1)),99)
        clamp_stroke(obj.data,count,original,Vector((0,0,1)),[(-.2,.3)]*len(original))
        for i in range(count):self.assertEqual(tuple(obj.data.vertices[i].co),tuple(original[i]))
        self.assertLessEqual(max(obj.data.vertices[i].co.z-original[i].z for i in range(count,len(original))),.300001)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SurfaceEdit))
(ROOT/'test_results'/'surface_edit.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Surface edit regression failed')
