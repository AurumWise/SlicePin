"""Repeated cuts must isolate plans, preserve siblings and survive save/load."""
import sys,math,json,unittest,tempfile
from pathlib import Path
import bpy,bmesh
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,data,workflow,connectors
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class Recut(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.source=None;self.s.saved_plans.clear();self.s.outlines.clear();self.s.owner_id=''
        self.s.mode='PLANE';self.s.connector_enabled=False;self.s.gap_mm=0;self.s.surface_cut_mode='LINE'
        self.root=self.make_source()
    def make_source(self,sphere=False):
        bm=bmesh.new()
        if sphere:bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=10)
        else:bmesh.ops.create_cube(bm,size=20)
        mesh=bpy.data.meshes.new('recut source');bm.to_mesh(mesh);bm.free()
        obj=bpy.data.objects.new('Recut source',mesh);bpy.context.scene.collection.objects.link(obj)
        bpy.context.view_layer.objects.active=obj;obj.select_set(True);bpy.context.view_layer.update();self.s.source=obj
        return obj
    def plane(self,axis='Z',location=None):
        self.s.mode='PLANE';bpy.ops.contour.add_plane();item=self.s.outlines[-1]
        if axis=='X':item.helper.rotation_euler.y=math.pi/2
        if axis=='Y':item.helper.rotation_euler.x=math.pi/2
        if location is not None:item.helper.location=Vector(location)
        bpy.context.view_layer.update();return item
    def choose(self,obj):
        for selected in bpy.context.selected_objects:selected.select_set(False)
        obj.hide_set(False);obj.select_set(True);bpy.context.view_layer.objects.active=obj
        self.assertEqual(bpy.ops.contour.use_active(),{'FINISHED'})
        self.assertEqual(self.s.source,obj)
    def first_cut(self):
        self.plane();parts=workflow.build(bpy.context,self.s)
        return sorted(parts,key=lambda o:sum(v.co.z for v in o.data.vertices))
    def good(self,parts):
        for p in parts:self.assertEqual(workflow.geo.mesh_metrics(p.data)['nonmanifold'],0)
    def test_01_recut_piece_preserves_sibling(self):
        lower,upper=self.first_cut();old_owner=self.s.owner_id;shape=connectors.fingerprint(upper.data)
        self.assertTrue(data.source_poll(None,lower));self.choose(lower)
        self.assertNotEqual(self.s.owner_id,old_owner);self.assertEqual(len(self.s.outlines),0)
        self.plane('X');parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2);self.good(parts)
        self.assertIn(upper.name,bpy.data.objects);self.assertFalse(upper.hide_get())
        self.assertEqual(shape,connectors.fingerprint(upper.data))
        self.assertTrue(lower.hide_get());self.assertTrue(self.root.hide_get())
        total=sum(workflow.geo.mesh_metrics(p.data)['volume'] for p in parts+[upper])
        self.assertAlmostEqual(total,8000,places=2)
    def test_02_pointer_selection_and_both_siblings(self):
        lower,upper=self.first_cut();self.s.source=lower;lower_owner=self.s.owner_id
        self.plane('X');a=workflow.build(bpy.context,self.s)
        self.s.source=upper;self.assertNotEqual(self.s.owner_id,lower_owner);self.assertEqual(len(self.s.outlines),0)
        self.plane('Y');b=workflow.build(bpy.context,self.s)
        self.assertEqual(len(a+b),4);self.good(a+b)
        self.assertTrue(all(not p.hide_get() for p in a+b))
        self.assertAlmostEqual(sum(workflow.geo.mesh_metrics(p.data)['volume'] for p in a+b),8000,places=2)
    def test_03_roundtrip_restores_deformation_and_pin(self):
        bpy.data.objects.remove(self.root,do_unlink=True);self.root=self.make_source(True)
        self.s.mode='SURFACE';self.s.connector_enabled=True
        item=actions.add_outline(bpy.context,self.s,[Vector((10*math.cos(i*math.tau/32),10*math.sin(i*math.tau/32),0)) for i in range(32)])
        cap=caps.prepare(bpy.context,item);count=cap['contour_boundary_count']
        from contour_tools.deform import displace
        original=[v.co.copy() for v in cap.data.vertices];weights=[max(0,1-(p.x*p.x+p.y*p.y)/100)**2 for p in original]
        displace(cap.data,count,original,weights,Vector((0,0,1)),.7);cap['contour_deformed']=True
        pin=item.pins[0];pin.preview.rotation_euler.rotate_axis('Z',.2)
        parts=workflow.build(bpy.context,self.s)
        uid=item.uid;owner=self.s.owner_id;shape=connectors.fingerprint(cap.data);matrix=pin.preview.matrix_basis.copy();preview=pin.preview
        self.choose(parts[0]);self.assertEqual(len(self.s.outlines),0)
        self.s.source=self.root;restored=self.s.outlines[0]
        self.assertEqual(restored.uid,uid);self.assertEqual(self.s.owner_id,owner)
        self.assertEqual(restored.surface,cap);self.assertEqual(connectors.fingerprint(cap.data),shape)
        self.assertTrue(cap['contour_deformed']);self.assertEqual(restored.pins[0].preview,preview)
        self.assertLess(max(abs(matrix[i][j]-preview.matrix_basis[i][j]) for i in range(4) for j in range(4)),1e-6)
    def test_04_helpers_still_rejected(self):
        item=self.plane();helper=item.helper;self.assertFalse(data.source_poll(None,helper))
        bpy.context.view_layer.objects.active=helper
        with self.assertRaisesRegex(RuntimeError,'готовую Mesh-деталь'):bpy.ops.contour.use_active()
        self.assertEqual(self.s.source,self.root)
    def test_05_failed_child_build_keeps_everything(self):
        lower,upper=self.first_cut();self.choose(lower);self.plane('X');parts=workflow.build(bpy.context,self.s)
        old_names=[p.name for p in parts];self.plane('Z',(0,0,100))
        with self.assertRaises(workflow.geo.GeometryError):workflow.build(bpy.context,self.s)
        self.assertEqual({o.name for o in workflow.results(self.s)},set(old_names))
        self.assertFalse(upper.hide_get());self.assertTrue(all(not p.hide_get() for p in parts));self.good(parts)
    def test_06_third_generation(self):
        lower,upper=self.first_cut();self.choose(lower);self.plane('X');a=workflow.build(bpy.context,self.s)
        self.choose(a[0]);self.plane('Y');b=workflow.build(bpy.context,self.s)
        leaves=[upper,a[1]]+b;self.assertEqual(len(leaves),4);self.good(leaves)
        self.assertTrue(all(not p.hide_get() for p in leaves))
        self.assertAlmostEqual(sum(workflow.geo.mesh_metrics(p.data)['volume'] for p in leaves),8000,places=2)
    def test_07_pocket_insert_can_be_cut(self):
        self.s.mode='GROOVE';self.s.depth_mm=3;self.s.floor_mm=.4
        actions.add_outline(bpy.context,self.s,[Vector((x,y,10)) for x,y in [(-4,-4),(4,-4),(4,4),(-4,4)]])
        first=workflow.build(bpy.context,self.s);insert=next(p for p in first if p.get('contour_is_insert'));body=next(p for p in first if not p.get('contour_is_insert'))
        volume=workflow.geo.mesh_metrics(insert.data)['volume'];self.choose(insert);self.plane()
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2);self.good(parts)
        self.assertFalse(body.hide_get());self.assertAlmostEqual(sum(workflow.geo.mesh_metrics(p.data)['volume'] for p in parts),volume,places=2)
    def test_08_saved_plans_survive_blend(self):
        lower,upper=self.first_cut();root_name=self.root.name;uid=self.s.outlines[0].uid;root_owner=self.s.owner_id
        self.choose(lower);self.plane('X');workflow.build(bpy.context,self.s)
        with tempfile.TemporaryDirectory(dir=ROOT/'test_results',prefix='plans_') as directory:
            path=str(Path(directory)/'plans.blend');bpy.ops.wm.save_as_mainfile(filepath=path);bpy.ops.wm.open_mainfile(filepath=path)
            self.s=bpy.context.scene.contour_settings;self.assertEqual(len(self.s.outlines),1)
            self.s.source=bpy.data.objects[root_name]
            self.assertEqual(self.s.owner_id,root_owner);self.assertEqual(self.s.outlines[0].uid,uid)
    def test_09_parent_rebuild_preserves_child_input(self):
        lower,upper=self.first_cut();lower_name=lower.name;shape=connectors.fingerprint(lower.data)
        self.choose(lower);self.plane('X');children=workflow.build(bpy.context,self.s)
        self.s.source=self.root;self.s.outlines[0].helper.location.z=1;bpy.context.view_layer.update()
        parent_parts=workflow.build(bpy.context,self.s)
        self.assertIn(lower_name,bpy.data.objects);self.assertEqual(shape,connectors.fingerprint(lower.data))
        self.assertEqual(lower.get('contour_role'),'SOURCE');self.assertTrue(all(p.hide_get() for p in children))
        self.choose(lower);self.assertEqual(len(self.s.outlines),1)
        self.assertTrue(all(p.hide_get() for p in parent_parts))
        self.good(workflow.build(bpy.context,self.s))

    def test_10_legacy_project_without_plan_pointer(self):
        lower,upper=self.first_cut();token=self.s.owner_id;uid=self.s.outlines[0].uid
        self.s.plan_source=None  # Existing .blend files predate this bookkeeping.
        self.choose(lower);self.assertEqual(len(self.s.outlines),0)
        self.plane('X');self.good(workflow.build(bpy.context,self.s))
        self.s.source=self.root
        self.assertEqual(self.s.owner_id,token);self.assertEqual(self.s.outlines[0].uid,uid)

result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Recut))
(ROOT/'test_results'/'recut.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Repeated cut checks failed')
