"""Light geometry regressions for cutting across faces along drawn lines."""
import sys,math,json,unittest
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import geometry as geo,actions,caps,workflow
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class LineCuts(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.active=0;self.s.owner_id=''
        self.s.mode='SURFACE';self.s.surface_cut_mode='LINE';self.s.connector_enabled=False
    def source(self,kind='cube',radius=10):
        bm=bmesh.new()
        if kind=='cube':bmesh.ops.create_cube(bm,size=20)
        elif kind=='sphere':bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=radius)
        elif kind=='cylinder':bmesh.ops.create_cone(bm,cap_ends=True,cap_tris=False,segments=32,radius1=10,radius2=10,depth=20)
        mesh=bpy.data.meshes.new('line QA');bm.to_mesh(mesh);bm.free()
        obj=bpy.data.objects.new('line QA',mesh);bpy.context.scene.collection.objects.link(obj)
        self.s.source=obj;bpy.context.view_layer.objects.active=obj;obj.select_set(True);bpy.context.view_layer.update()
        return obj
    def check_parts(self,parts):
        self.assertEqual(len(parts),2)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
        if not any(p.enabled for item in self.s.outlines for p in item.pins):
            expected=geo.mesh_metrics(self.s.source.data)['volume']
            self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),expected,delta=expected*1e-5)
    def test_01_coarse_face_obeys_drawn_edges(self):
        obj=self.source();loop=[Vector((x,y,10)) for x,y in [(-4.7,-3.3),(4.1,-4.6),(5.2,3.4),(-3.1,4.9)]]
        bm,routes,groups=geo.surface_graph(obj.data,[loop],modes=['LINE'])
        try:
            ring=[bm.verts[i].co for i in routes[0]]
            self.assertEqual(len(groups),2)
            self.assertLess(max(min(geo.segment_distance(p,a,b) for a,b in zip(loop,loop[1:]+loop[:1])) for p in ring),1e-4)
            for p in loop:self.assertLess(min((p-q).length for q in ring),1e-4)
        finally:bm.free()
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_02_sphere_seam_stays_on_skin(self):
        obj=self.source('sphere');z=2.3;r=(100-z*z)**.5
        loop=[Vector((r*math.cos(i*math.tau/17+.07),r*math.sin(i*math.tau/17+.07),z)) for i in range(17)]
        item=actions.add_outline(bpy.context,self.s,loop);cap=caps.prepare(bpy.context,item)
        tree=geo.mesh_bvh(obj.data)
        for p in cap.data.vertices[:cap['contour_boundary_count']]:self.assertLess(tree.find_nearest(p.co)[3],1e-4)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_03_cylinder_ngon_and_side(self):
        obj=self.source('cylinder');loop=[Vector(p) for p in [(3,-3,10),(10,-3,7),(10,3,7),(3,3,10)]]
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_04_deformation_keeps_exact_boundary(self):
        self.source();loop=[Vector((x,y,10)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]]
        item=actions.add_outline(bpy.context,self.s,loop);cap=caps.prepare(bpy.context,item)
        count=cap['contour_boundary_count'];rim=[v.co.copy() for v in cap.data.vertices[:count]]
        from contour_tools.deform import displace
        original=[v.co.copy() for v in cap.data.vertices]
        displace(cap.data,count,original,[1.]*len(original),Vector((0,0,-1)),.5)
        cap['contour_deformed']=True
        self.check_parts(workflow.build(bpy.context,self.s))
        self.assertTrue(all((p-v.co).length<1e-6 for p,v in zip(rim,cap.data.vertices)))
        patch=[v.co for v in cap.data.vertices[count:]]
        for body in workflow.results(self.s):
            self.assertTrue(any(min((v.co-p).length for v in body.data.vertices)<1e-4 for p in patch))
    def test_05_mixed_modes_two_caps(self):
        self.source();self.s.surface_cut_mode='POLYGONS'
        a=actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(-7,-3),(-2,-3),(-2,3),(-7,3)]])
        caps.prepare(bpy.context,a);self.s.surface_cut_mode='LINE'
        b=actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(2,-3),(7,-3),(7,3),(2,3)]])
        caps.prepare(bpy.context,b)
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),3)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
    def test_06_failed_line_is_editable_and_can_switch(self):
        self.source();item=actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(-4,-4),(4,4),(-4,4),(4,-4)]])
        with self.assertRaises(geo.GeometryError):caps.prepare(bpy.context,item)
        self.assertTrue(item.surface_error);self.assertIsNotNone(item.helper)
        from contour_tools.capture import replace_points
        replace_points(item,[Vector((x,y,10)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]])
        caps.prepare(bpy.context,item);self.assertFalse(item.surface_error)
        item.surface_cut_mode='POLYGONS';self.assertFalse(item.surface_error)
        item.surface_cut_mode='LINE';self.assertFalse(item.surface_error)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_07_pin_on_exact_cap(self):
        self.source('sphere');self.s.connector_enabled=True
        loop=[Vector((10*math.cos(i*math.tau/21+.03),10*math.sin(i*math.tau/21+.03),0)) for i in range(21)]
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.assertFalse(item.surface_error);self.assertEqual(len(item.pins),1)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_08_original_vertices_and_edges(self):
        self.source('sphere')
        loop=[Vector((10*math.cos(i*math.tau/32),10*math.sin(i*math.tau/32),0)) for i in range(32)]
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.check_parts(workflow.build(bpy.context,self.s))
    def test_09_two_line_loops_in_one_coarse_face(self):
        self.source()
        for dx in [-4.5,4.5]:
            item=actions.add_outline(bpy.context,self.s,[Vector((dx+x,y,10)) for x,y in [(-2,-3),(2,-3),(2,3),(-2,3)]])
            caps.prepare(bpy.context,item)
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),3)
        for body in parts:self.assertEqual(geo.mesh_metrics(body.data)['nonmanifold'],0)
    def test_10_mixed_plan_preserves_deformed_exact_cap(self):
        self.source();loop=[Vector((x,y,10)) for x,y in [(2,-3),(7,-3),(7,3),(2,3)]]
        item=actions.add_outline(bpy.context,self.s,loop);cap=caps.prepare(bpy.context,item)
        count=cap['contour_boundary_count'];original=[v.co.copy() for v in cap.data.vertices]
        from contour_tools.deform import displace
        displace(cap.data,count,original,[1.]*len(original),Vector((0,0,-1)),.7);cap['contour_deformed']=True
        self.s.surface_cut_mode='POLYGONS'
        other=actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(-7,-3),(-2,-3),(-2,3),(-7,3)]])
        caps.prepare(bpy.context,other)
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),3)
        matched=0
        for body in parts:
            if any(v.co.z<9.5 and v.co.z>9.1 and 3<v.co.x<6 and abs(v.co.y)<2 for v in body.data.vertices):matched+=1
            self.assertEqual(geo.mesh_metrics(body.data)['nonmanifold'],0)
        self.assertEqual(matched,2)
    def test_11_small_sphere_near_original_vertex(self):
        self.source('sphere',radius=4)
        loop=[Vector((4*math.cos(i*math.tau/32),4*math.sin(i*math.tau/32),0)) for i in range(32)]
        item=actions.add_outline(bpy.context,self.s,loop);caps.prepare(bpy.context,item)
        self.check_parts(workflow.build(bpy.context,self.s))

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(LineCuts))
(ROOT/'test_results'/'line_cuts.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Line cut regressions failed')
