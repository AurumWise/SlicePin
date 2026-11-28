"""Exercise actual file export from whole collections, including hidden children."""
import sys,struct,tempfile,unittest,json
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
import bpy,bmesh
from mathutils import Matrix
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import exporting,metadata
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


def collection(name,parent=None):
    c=bpy.data.collections.new(name)
    (parent or bpy.context.scene.collection).children.link(c)
    return c


def cube(name,c):
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=2)
    mesh=bpy.data.meshes.new(name);bm.to_mesh(mesh);bm.free()
    obj=bpy.data.objects.new(name,mesh);c.objects.link(obj)
    return obj


def vertices(path):
    raw=Path(path).read_bytes();n=struct.unpack_from('<I',raw,80)[0]
    return [struct.unpack_from('<fff',raw,84+i*50+12+j*12) for i in range(n) for j in range(3)]


class CollectionExport(unittest.TestCase):
    def setUp(self):
        for o in list(bpy.data.objects):bpy.data.objects.remove(o,do_unlink=True)
        for c in list(bpy.data.collections):bpy.data.collections.remove(c)
        self.s=bpy.context.scene.contour_settings
        self.s.source=None;self.s.export_collection=None;self.s.export_format='STL';self.s.size_basis='MODEL_MM'
        self.c=collection('Chosen');self.child=collection('Nested',self.c)
        self.a=cube('First',self.c);self.b=cube('Hidden',self.child)
        self.other=cube('Outside',collection('Other'))
        self.b.hide_set(True);self.b.hide_viewport=True;self.b.hide_select=True
        self.empty=bpy.data.objects.new('Empty',None);self.c.objects.link(self.empty)
        bpy.context.view_layer.objects.active=self.other;self.other.select_set(True)
        self.s.export_collection=self.c
        bpy.context.view_layer.update()

    def test_01_recursive_deduplicated_mesh_models(self):
        self.child.objects.link(self.a)
        self.assertEqual(exporting.models(self.c),[self.a,self.b])
        self.assertNotIn(self.other,exporting.models(self.c))

    def test_02_hidden_excluded_nested_meshes_are_exported_without_scene_changes(self):
        layer=bpy.context.view_layer.layer_collection.children[self.c.name].children[self.child.name]
        layer.exclude=True;self.child.hide_viewport=True
        before=(len(bpy.data.objects),len(bpy.data.meshes),len(bpy.data.collections))
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(bpy.ops.contour.export_parts(directory=d),{'FINISHED'})
            self.assertEqual(sorted(p.name for p in Path(d).glob('*.stl')),['First.stl','Hidden.stl'])
            self.assertEqual(len(vertices(Path(d)/'Hidden.stl')),36)
        self.assertEqual(before,(len(bpy.data.objects),len(bpy.data.meshes),len(bpy.data.collections)))
        self.assertTrue(layer.exclude and self.child.hide_viewport and self.b.hide_viewport and self.b.hide_select)
        self.assertEqual(bpy.context.selected_objects,[self.other]);self.assertEqual(bpy.context.active_object,self.other)

    def test_03_modifiers_and_parent_world_transforms_are_exported(self):
        parent=bpy.data.objects.new('Parent',None);self.c.objects.link(parent)
        parent.location=(10,0,0);parent.rotation_euler.z=1.5707963267948966
        self.b.parent=parent;self.b.location=(3,0,0)
        mod=self.b.modifiers.new('Two cubes','ARRAY');mod.count=2;mod.relative_offset_displace=(3,0,0)
        # Temporarily visible for evaluation, then exclude the parent collection.
        self.b.hide_viewport=False;bpy.context.view_layer.update()
        world=self.b.matrix_world.copy()
        self.b.hide_viewport=True
        layer=bpy.context.view_layer.layer_collection.children[self.c.name].children[self.child.name];layer.exclude=True
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(bpy.ops.contour.export_parts(directory=d),{'FINISHED'})
            points=vertices(Path(d)/'Hidden.stl')
            self.assertEqual(len(points),72)
            self.assertAlmostEqual(min(p[0] for p in points),9,places=4)
            self.assertAlmostEqual(max(p[0] for p in points),11,places=4)
            self.assertAlmostEqual(min(p[1] for p in points),2,places=4)
            self.assertAlmostEqual(max(p[1] for p in points),10,places=4)
        self.assertEqual(self.b.parent,parent);self.assertEqual(self.b.matrix_world,world)
        self.assertEqual(len(self.b.modifiers),1)

    def test_04_obj_uses_same_collection_including_hidden(self):
        self.s.export_format='OBJ'
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(bpy.ops.contour.export_parts(directory=d),{'FINISHED'})
            files=sorted(Path(d).glob('*.obj'));self.assertEqual(len(files),2)
            self.assertTrue(all(sum(l.startswith('v ') for l in p.read_text().splitlines())==8 for p in files))
            self.assertFalse(list(Path(d).glob('*.mtl')))

    def test_05_overwrite_is_refused_before_writing_anything(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'Hidden.stl';path.write_bytes(b'keep me')
            with self.assertRaisesRegex(RuntimeError,'Файлы уже существуют'):
                bpy.ops.contour.export_parts(directory=d)
            self.assertEqual(path.read_bytes(),b'keep me');self.assertFalse((Path(d)/'First.stl').exists())

    def test_06_failed_export_rolls_back_only_new_files_and_temporary_objects(self):
        before=(len(bpy.data.objects),len(bpy.data.meshes),len(bpy.data.collections))
        native=bpy.ops.wm.stl_export;calls=[]
        def fail_second(**kw):
            calls.append(kw)
            if len(calls)==2:raise RuntimeError('test failure')
            return native(**kw)
        proxy=SimpleNamespace(data=bpy.data,ops=SimpleNamespace(wm=SimpleNamespace(stl_export=fail_second)))
        with tempfile.TemporaryDirectory() as d:
            with patch.object(exporting,'bpy',proxy),self.assertRaisesRegex(RuntimeError,'test failure'):
                exporting.write(bpy.context,[self.a,self.b],[str(Path(d)/'a.stl'),str(Path(d)/'b.stl')],'STL')
            self.assertFalse(list(Path(d).iterdir()))
        self.assertEqual(before,(len(bpy.data.objects),len(bpy.data.meshes),len(bpy.data.collections)))
        self.assertEqual(bpy.context.selected_objects,[self.other]);self.assertEqual(bpy.context.active_object,self.other)

    def test_07_collection_must_be_chosen_no_current_plan_fallback(self):
        self.s.export_collection=None
        with tempfile.TemporaryDirectory() as d,self.assertRaisesRegex(RuntimeError,'Выберите коллекцию'):
            bpy.ops.contour.export_parts(directory=d)

    def test_08_contact_labels_and_urls(self):
        self.assertEqual(metadata.COMMUNITY_LINKS['YOUTUBE'][2],'Связь с автором')
        self.assertEqual(metadata.COMMUNITY_LINKS['BOOSTY'][2],'Обновления и связь с автором')
        self.assertEqual(metadata.COMMUNITY_LINKS['YOUTUBE'][1],'https://www.youtube.com/@AurumWise')
        self.assertEqual(metadata.COMMUNITY_LINKS['BOOSTY'][1],'https://boosty.to/aurumwise')


suite=unittest.defaultTestLoader.loadTestsFromTestCase(CollectionExport)
result=unittest.TextTestRunner(verbosity=2).run(suite)
(ROOT/'test_results'/'collection_export.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise SystemExit(1)
