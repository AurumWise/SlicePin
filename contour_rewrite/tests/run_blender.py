"""Run with Blender --background --factory-startup --python this_file."""
import importlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import bmesh
import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import contour_tools
from contour_tools import actions, geometry as geo, workflow, pockets

contour_tools.register();bpy.context.scene.unit_settings.system='NONE'
bpy.context.scene.unit_settings.scale_length = .001


def cube(size=20, thickness=None):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=size)
    if thickness:
        for v in bm.verts:
            v.co.z *= thickness/size
    mesh = bpy.data.meshes.new('test cube')
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def sphere():
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=48, v_segments=24, radius=10)
    mesh = bpy.data.meshes.new('test sphere')
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def circle(z, radius=None, count=48):
    radius = radius if radius is not None else math.sqrt(100-z*z)
    return [Vector((radius*math.cos(i*math.tau/count), radius*math.sin(i*math.tau/count), z)) for i in range(count)]


def square(z=10):
    return [Vector((-5,-5,z)), Vector((5,-5,z)), Vector((5,5,z)), Vector((-5,5,z))]


def object_for(mesh):
    obj = bpy.data.objects.new('Source', mesh)
    bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.context.view_layer.update()
    return obj


def reset():
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    settings = bpy.context.scene.contour_settings
    settings.outlines.clear()
    settings.active = 0
    settings.source = None
    settings.owner_id = ''
    settings.mode = 'SURFACE'
    settings.connector_enabled=False
    settings.connector_auto_size=False
    return settings


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.settings = reset()

    def test_01_plane_caps_volume(self):
        mesh = cube()
        parts = geo.plane_split(mesh, Vector((0,0,0)), Vector((0,0,1)))
        self.assertEqual(len(parts), 2)
        for part in parts:
            metrics = geo.mesh_metrics(part)
            self.assertEqual(metrics['nonmanifold'], 0, metrics)
            self.assertAlmostEqual(metrics['volume'], 4000, places=3)

    def test_02_three_planes_one_build(self):
        source = object_for(cube())
        self.settings.source = source
        for z in (-5,0,5):
            bpy.ops.contour.add_plane()
            self.settings.outlines[-1].helper.location.z = z
        bpy.context.view_layer.update()
        result = workflow.build(bpy.context, self.settings)
        self.assertEqual(len(result), 4)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in result), 8000, places=2)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold'] == 0 for o in result))

    def test_03_three_surface_loops(self):
        mesh = sphere()
        heights = (-10*math.sin(math.pi/6), 0., 10*math.sin(math.pi/6))
        parts, routes = geo.surface_split(mesh, [circle(z) for z in heights])
        self.assertEqual(len(parts), 4)
        self.assertEqual(len(routes), 3)
        for part in parts:
            self.assertEqual(geo.mesh_metrics(part)['nonmanifold'], 0)
        total = sum(geo.mesh_metrics(part)['volume'] for part in parts)
        self.assertAlmostEqual(total, geo.mesh_metrics(mesh)['volume'], delta=.02)

    def test_04_pocket_and_separate_insert(self):
        source = object_for(cube())
        self.settings.source, self.settings.mode = source, 'GROOVE'
        operation = actions.add_outline(bpy.context, self.settings, square())
        self.assertTrue(operation.helper.data.splines[0].use_cyclic_u)
        original = geo.mesh_metrics(source.data)
        output = workflow.build(bpy.context, self.settings)
        self.assertEqual(len(output), 2)
        metrics = geo.mesh_metrics(output[0].data)
        self.assertEqual(metrics['nonmanifold'], 0)
        self.assertGreater(metrics['volume'], 7400)
        self.assertLess(metrics['volume'], original['volume']-40)
        tree = geo.mesh_bvh(output[0].data)
        center = tree.ray_cast(Vector((0,0,11)), Vector((0,0,-1)))[0]
        bottom = tree.ray_cast(Vector((5,0,11)), Vector((0,0,-1)))[0]
        self.assertAlmostEqual(center.z, 7.85, places=3)
        self.assertAlmostEqual(bottom.z, 7.85, places=3)
        insert=output[1]
        self.assertTrue(insert.get('contour_is_insert'))
        self.assertEqual(geo.mesh_metrics(insert.data)['nonmanifold'],0)
        self.assertAlmostEqual(min(v.co.z for v in insert.data.vertices),8,places=3)
        self.assertAlmostEqual(max(v.co.z for v in insert.data.vertices),10,places=3)
        self.assertEqual(geo.mesh_metrics(source.data), original)

    def test_05_thin_wall_rejected(self):
        mesh = cube(thickness=1)
        with self.assertRaisesRegex(geo.GeometryError, 'стенку'):
            pockets.volumes(mesh, square(.5), 2., .15, .15, .4)

    def test_06_failed_rebuild_keeps_previous(self):
        source = object_for(cube())
        self.settings.source, self.settings.mode = source, 'GROOVE'
        operation = actions.add_outline(bpy.context, self.settings, square())
        old = workflow.build(bpy.context, self.settings)
        old_names = [o.name for o in old]
        operation.depth_mm = 100
        before_counts = (len(bpy.data.objects), len(bpy.data.meshes), len(bpy.data.collections))
        with self.assertRaises(geo.GeometryError):
            workflow.build(bpy.context, self.settings)
        self.assertEqual(sorted(o.name for o in workflow.results(self.settings)), sorted(old_names))
        self.assertEqual(before_counts, (len(bpy.data.objects), len(bpy.data.meshes), len(bpy.data.collections)))

    def test_07_invalid_loop_rejected(self):
        with self.assertRaises(geo.GeometryError):
            geo.clean_loop([(0,0,0), (1,0,0), (0,0,0)], .001)

    def test_08_stl_obj_export_mm_and_no_overwrite(self):
        source = object_for(cube())
        self.settings.source = source
        bpy.ops.contour.add_plane()
        bpy.context.view_layer.update()
        result = workflow.build(bpy.context, self.settings)
        self.settings.export_collection=result[0].users_collection[0]
        with tempfile.TemporaryDirectory() as directory:
            self.settings.export_format = 'STL'
            self.assertEqual(bpy.ops.contour.export_parts(directory=directory), {'FINISHED'})
            self.assertEqual(len(list(Path(directory).glob('*.stl'))), 2)
            self.settings.export_format = 'OBJ'
            self.assertEqual(bpy.ops.contour.export_parts(directory=directory), {'FINISHED'})
            files = list(Path(directory).glob('*.obj'))
            self.assertEqual(len(files), 2)
            vertices = [tuple(map(float, line.split()[1:])) for line in files[0].read_text().splitlines() if line.startswith('v ')]
            self.assertAlmostEqual(max(abs(value) for point in vertices for value in point), 10, places=4)

    def test_09_negative_nonuniform_transform(self):
        source = object_for(cube())
        source.scale = (-1, 2, .5)
        bpy.context.view_layer.update()
        snap = geo.snapshot(source, bpy.context.evaluated_depsgraph_get())
        self.assertAlmostEqual(geo.mesh_metrics(snap)['volume'], 8000, places=2)
        self.assertEqual(geo.mesh_metrics(snap)['nonmanifold'], 0)

    def test_10_project_save_load(self):
        source = object_for(cube())
        self.settings.source, self.settings.mode = source, 'GROOVE'
        item = actions.add_outline(bpy.context, self.settings, square())
        item.width_mm = 1.75
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory)/'roundtrip.blend')
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            settings = bpy.context.scene.contour_settings
            self.assertAlmostEqual(settings.outlines[0].width_mm, 1.75)
            self.assertTrue(settings.outlines[0].helper.data.splines[0].use_cyclic_u)

    def test_11_unregister_register(self):
        contour_tools.unregister()
        contour_tools.register()
        self.assertTrue(hasattr(bpy.context.scene, 'contour_settings'))

    def test_12_groove_self_intersection_rejected(self):
        points=[Vector(p) for p in [(-5,-5,10),(5,5,10),(-5,5,10),(5,-5,10)]]
        with self.assertRaisesRegex(geo.GeometryError,'пересекает'):
            pockets.volumes(cube(),points,2.,.15,.15,.4)

    def test_13_curved_closed_groove(self):
        source=object_for(sphere())
        self.settings.source,self.settings.mode=source,'GROOVE'
        item=actions.add_outline(bpy.context,self.settings,circle(10*math.cos(math.pi/4)))
        item.width_mm,item.depth_mm,item.floor_mm=.8,.5,.2
        bpy.context.view_layer.update()
        output=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(output),2)
        self.assertEqual(geo.mesh_metrics(output[0].data)['nonmanifold'],0)

    def test_14_bezier_input_and_rebuild(self):
        source=object_for(cube())
        self.settings.source,self.settings.mode=source,'GROOVE'
        item=actions.add_outline(bpy.context,self.settings,square(),method='POLYLINE')
        self.assertEqual(item.helper.data.splines[0].type,'BEZIER')
        bpy.context.view_layer.update()
        first=workflow.build(bpy.context,self.settings)
        first_name=first[0].name
        first_volume=geo.mesh_metrics(first[0].data)['volume']
        item.depth_mm=3
        second=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(workflow.results(self.settings)),2)
        self.assertEqual(second[0].name,first_name)
        self.assertLess(geo.mesh_metrics(second[0].data)['volume'],first_volume)

    def test_15_hand_plane_is_parallel_to_camera_rays(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='PLANE'
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in result),8000,places=3)
        for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_16_open_curved_projection(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='CURVE'
        item=create_projected(bpy.context,self.settings,[Vector((-16,-3,0)),Vector((-5,1,0)),Vector((5,4,0)),Vector((16,-2,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        self.assertFalse(item.helper.data.splines[0].use_cyclic_u)
        self.assertIsNotNone(item.surface)
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in result),8000,delta=.05)
        for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_17_plane_pin_and_clearance(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        self.assertEqual(len(item.pins),1)
        self.assertIsNotNone(item.pins[0].preview)
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        volumes=sorted(geo.mesh_metrics(o.data)['volume'] for o in result)
        self.assertLess(volumes[0],4000-50)
        self.assertGreater(volumes[1],4000+50)
        self.assertLess(sum(volumes),8000)
        for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_18_curved_cut_pin(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='CURVE';self.settings.connector_enabled=True
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((0,3,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_19_edit_pin_mesh_is_used(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        for vertex in item.pins[0].preview.data.vertices:vertex.co.x*=.5
        original=geo.mesh_metrics(item.pins[0].preview.data)['volume']
        result=workflow.build(bpy.context,self.settings)
        gain=max(geo.mesh_metrics(o.data)['volume'] for o in result)-4000
        self.assertAlmostEqual(gain,original*.5,delta=.1)

    def test_20_surface_outline_pin(self):
        self.settings.source=object_for(sphere());self.settings.mode='SURFACE';self.settings.connector_enabled=True
        item=actions.add_outline(bpy.context,self.settings,circle(0))
        self.assertEqual(len(item.pins),1)
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_21_perspective_curved_projection(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='CURVE'
        item=create_projected(bpy.context,self.settings,[Vector((-15,-1,0)),Vector((0,3,0)),Vector((15,-1,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)),True)
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in result),8000,delta=.1)

    def test_22_pin_profiles_and_side(self):
        from contour_tools.previews import create_projected
        for shape in ('BOX','HEX','CHAMFER_BOX'):
            reset();self.settings=bpy.context.scene.contour_settings
            self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
            self.settings.connector_shape=shape
            item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                                  Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
            item.pins[0].side='B'
            result=workflow.build(bpy.context,self.settings)
            for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_24_tapered_chamfer_pin_faces_and_both_sides(self):
        from contour_tools import connectors
        from contour_tools.previews import create_projected
        for side in ('A','B'):
            reset();self.settings=bpy.context.scene.contour_settings
            self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
            self.settings.connector_shape='CHAMFER_BOX';self.settings.connector_side=side
            item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                                  Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
            pin=item.pins[0];mesh=pin.preview.data
            self.assertEqual(geo.mesh_metrics(mesh)['nonmanifold'],0)
            sign=1 if side=='A' else -1
            base=[v.co for v in mesh.vertices if v.co.z*sign<0]
            tip=[v.co for v in mesh.vertices if v.co.z*sign>0]
            self.assertLess(max(abs(v.x) for v in tip),max(abs(v.x) for v in base))
            self.assertGreater(len(mesh.polygons),6)
            self.assertTrue(any(len(p.vertices)==3 for p in mesh.polygons))
            result=workflow.build(bpy.context,self.settings)
            self.assertEqual(len(result),2)
            for obj in result:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)

    def test_25_chamfer_side_flip_preserves_custom_mesh(self):
        from contour_tools import connectors
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
        self.settings.connector_shape='CHAMFER_BOX';self.settings.connector_side='A'
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        pin=item.pins[0]
        for v in pin.preview.data.vertices:v.co.x*=.75
        original=[v.co.copy() for v in pin.preview.data.vertices]
        pin.side='B'
        for before,after in zip(original,pin.preview.data.vertices):
            self.assertAlmostEqual(before.x,after.co.x)
            self.assertAlmostEqual(before.y,after.co.y)
            self.assertAlmostEqual(before.z,-after.co.z)

    def test_26_auto_chamfer_camera_plane_flip(self):
        from contour_tools.previews import create_projected
        self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
        self.settings.connector_shape='CHAMFER_BOX';self.settings.connector_side='A';self.settings.connector_auto_size=True
        item=create_projected(bpy.context,self.settings,[Vector((-12.56,.38917064666748047,0)),Vector((12.9,.38917064666748047,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,42)))
        item.helper.matrix_world[1][1]=9.536742595628311e-08
        item.helper.matrix_world[2][2]=9.536742595628311e-08
        bpy.context.view_layer.update()
        item.pins[0].side='B'
        result=workflow.build(bpy.context,self.settings)
        self.assertEqual(len(result),2)

    def test_27_inside_does_not_count_zero_distance_rehit(self):
        from contour_tools.connectors import inside
        parts=geo.plane_split(cube(),Vector((0,.38917064666748047,0)),Vector((0,1,9.536742595628311e-08)))
        point=Vector((0,2.369170665740967,4.003524736617692e-06))
        matches=[inside(geo.mesh_bvh(m),point,max(geo.extent(m)*1e-7,1e-8)) for m in parts]
        self.assertEqual(sum(matches),1)

    def test_23_pin_transform_is_not_reset(self):
        from contour_tools.previews import create_projected
        from contour_tools.connectors import inside
        self.settings.source=object_for(cube());self.settings.mode='PLANE';self.settings.connector_enabled=True
        item=create_projected(bpy.context,self.settings,[Vector((-15,0,0)),Vector((15,0,0))],
                              Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
        item.pins[0].preview.matrix_basis.translation.x+=4
        result=workflow.build(bpy.context,self.settings)
        body=max(result,key=lambda o:geo.mesh_metrics(o.data)['volume'])
        tree=geo.mesh_bvh(body.data)
        self.assertTrue(inside(tree,Vector((4,2,0)),1e-6))
        self.assertFalse(inside(tree,Vector((-1,2,0)),1e-6))


if __name__ == '__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(GeometryTests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    report = {"blender":bpy.app.version_string, "run":result.testsRun,
              "failures":[(str(t), text) for t,text in result.failures],
              "errors":[(str(t), text) for t,text in result.errors]}
    report_path = ROOT/'test_results'/'integration.json'
    report_path.parent.mkdir(exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    if not result.wasSuccessful():
        raise RuntimeError('Contour geometry checks failed')
