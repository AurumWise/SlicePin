"""Duplicate faces must not crash finite cuts or trigger a global vertex weld."""
import sys,json,unittest
from pathlib import Path
import bpy,bmesh
from types import SimpleNamespace as NS
from unittest.mock import patch
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import meshprep,geometry as geo,connectors,previews,workflow,projectedcuts
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'


def cube_with_extra(kind='opposite_triangles'):
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=20);bm.verts.index_update()
    positions=[tuple(v.co) for v in bm.verts];faces=[tuple(v.index for v in f.verts) for f in bm.faces]
    bm.free()
    if kind=='same_quad':faces.append(faces[0])
    elif kind=='opposite_quads':
        n=len(positions);positions.extend(((-14,-12,-4),(-14,-12,4)))
        f=(0,1,n+1,n);faces.extend((f,tuple(reversed(f))))
    elif kind=='opposite_triangles':
        n=len(positions);positions.append((-14,-12,0));faces.extend(((0,1,n),(n,1,0)))
    mesh=bpy.data.meshes.new('Duplicate fixture');mesh.from_pydata(positions,[],faces);mesh.update()
    return mesh


class SkinPreparation(unittest.TestCase):
    def setUp(self):
        for o in list(bpy.data.objects):bpy.data.objects.remove(o,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.owner_id='';self.s.active=-1
        self.s.mode='CURVE';self.s.cut_mode='LINE';self.s.connector_enabled=False;self.s.connector_auto_size=False
    def prepare(self,mesh):
        bm=bmesh.new();bm.from_mesh(mesh)
        try:
            report=meshprep.triangulate_skin(bm);out=bpy.data.meshes.new('Prepared fixture');bm.to_mesh(out)
            return report,out
        finally:bm.free()
    def source(self,kind):
        obj=bpy.data.objects.new('Source',cube_with_extra(kind));bpy.context.scene.collection.objects.link(obj)
        self.s.source=obj;bpy.context.view_layer.objects.active=obj;obj.select_set(True);bpy.context.view_layer.update()
        return obj
    def curve(self):
        return previews.create_projected(bpy.context,self.s,[Vector((-15,0,0)),Vector((0,1,0)),Vector((15,0,0))],
            Vector((0,0,-1)),Vector((1,0,0)),Vector((0,1,0)),Vector((0,0,40)))
    def test_01_healthy_cube_retains_volume_and_topology(self):
        mesh=cube_with_extra('none');before=connectors.fingerprint(mesh,topology=True)
        report,out=self.prepare(mesh)
        self.assertEqual(report['removed_faces'],0);self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0)
        self.assertAlmostEqual(geo.mesh_metrics(out)['volume'],8000,places=3)
        self.assertEqual(connectors.fingerprint(mesh,topology=True),before)
    def test_02_opposing_fin_faces_cancel_as_a_pair(self):
        mesh=cube_with_extra();report,out=self.prepare(mesh)
        self.assertEqual(report['cancelled_pairs'],1);self.assertEqual(report['removed_faces'],2)
        self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0);self.assertEqual(len(out.vertices),8)
        self.assertAlmostEqual(geo.mesh_metrics(out)['volume'],8000,places=3)
    def test_03_repeated_face_in_same_direction_is_kept_once(self):
        mesh=cube_with_extra('same_quad');report,out=self.prepare(mesh)
        self.assertEqual(report['repeated_faces'],1);self.assertEqual(report['cancelled_pairs'],0)
        self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0)
        self.assertAlmostEqual(geo.mesh_metrics(out)['volume'],8000,places=3)
    def test_04_opposing_polygons_cancel_before_different_diagonals(self):
        mesh=cube_with_extra('opposite_quads');report,out=self.prepare(mesh)
        self.assertEqual(report['cancelled_pairs'],1);self.assertEqual(report['removed_faces'],2)
        self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0)
    def test_05_coincident_vertices_of_separate_solids_are_not_welded(self):
        bm=bmesh.new()
        for x in (-10,10):
            verts=bmesh.ops.create_cube(bm,size=20)['verts'];bmesh.ops.translate(bm,verts=verts,vec=Vector((x,0,0)))
        mesh=bpy.data.meshes.new('Touching cubes');bm.to_mesh(mesh);bm.free()
        report,out=self.prepare(mesh)
        self.assertEqual(report['removed_faces'],0);self.assertEqual(len(out.vertices),16)
        self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0)
    def test_06_duplicate_source_can_be_cut_without_raw_face_error(self):
        obj=self.source('opposite_triangles');before=connectors.fingerprint(obj.data,topology=True);self.curve()
        parts=workflow.build(bpy.context,self.s)
        self.assertEqual(len(parts),2);self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),8000,places=3)
        self.assertEqual(connectors.fingerprint(obj.data,topology=True),before)
    def test_07_material_and_smooth_style_are_preserved(self):
        mesh=cube_with_extra('same_quad')
        for p in mesh.polygons:p.material_index=2;p.use_smooth=True
        _,out=self.prepare(mesh)
        self.assertTrue(all(p.material_index==2 and p.use_smooth for p in out.polygons))
    def test_08_clipping_rejects_outside_segment_with_near_boundary_endpoint(self):
        clipped=projectedcuts.clip_segment(Vector((-10,0,0)),Vector((-1e-9,0,1)),[(Vector(),Vector((1,0,0)))],1e-6)
        self.assertIsNone(clipped)
    def test_09_clipping_retains_only_inside_fraction(self):
        result=projectedcuts.clip_segment(Vector((-2,0,0)),Vector((2,0,0)),[(Vector(),Vector((1,0,0)))],1e-6)
        self.assertEqual(result,(Vector((0,0,0)),Vector((2,0,0))))
    def test_10_rounded_shared_knots_do_not_add_new_rim_vertices(self):
        self.source('none');item=self.curve();field=projectedcuts.Curtain(item,self.s.source)
        ring=[Vector((-1.5,.9,2)),Vector((.00003,1,2)),Vector((1.5,.9,2)),
              Vector((1.5,.9,-2)),Vector((-.00003,1,-2)),Vector((-1.5,.9,-2))]
        # The knife intersection knows these are the same stroke knot even
        # when float coordinates at the front/back differ by a few microns.
        field.knot_parameters[tuple(ring[1])]=field.lengths[1]
        field.knot_parameters[tuple(ring[4])]=field.lengths[1]
        positions,faces,count=field.patch(ring)
        self.assertEqual(count,len(ring));self.assertEqual(positions[:count],ring)
        incidence={}
        for face in faces:
            for a,b in zip(face,face[1:]+face[:1]):
                edge=tuple(sorted((a,b)));incidence[edge]=incidence.get(edge,0)+1
        self.assertEqual(sum(n==1 for n in incidence.values()),len(ring))
    def test_11_mixed_duplicate_orientations_keep_one_outer_face(self):
        mesh=cube_with_extra('none');coords=[tuple(v.co) for v in mesh.vertices]
        faces=[tuple(f.vertices) for f in mesh.polygons];face=faces[0]
        copy=bpy.data.meshes.new('Mixed duplicate orientations')
        copy.from_pydata(coords,[],faces+[face,face,tuple(reversed(face))]);copy.update()
        report,out=self.prepare(copy)
        self.assertEqual(report['cancelled_pairs'],1);self.assertEqual(report['repeated_faces'],1)
        self.assertEqual(geo.mesh_metrics(out)['nonmanifold'],0)
        self.assertAlmostEqual(geo.mesh_metrics(out)['volume'],8000,places=3)
    def test_12_small_socket_cannot_erase_the_body(self):
        self.assertFalse(workflow.boolean_volume_valid('DIFFERENCE',32000,11,.000002))
        self.assertTrue(workflow.boolean_volume_valid('DIFFERENCE',32000,11,31994))
    def test_13_union_and_intersection_obey_solid_volume_bounds(self):
        self.assertTrue(workflow.boolean_volume_valid('UNION',1000,7,1003))
        self.assertFalse(workflow.boolean_volume_valid('UNION',1000,7,1800))
        self.assertFalse(workflow.boolean_volume_valid('UNION',1000,7,900))
        self.assertTrue(workflow.boolean_volume_valid('INTERSECT',1000,7,0))
        self.assertFalse(workflow.boolean_volume_valid('INTERSECT',1000,7,1000))
    def test_14_cut_corrects_inconsistent_winding_on_the_result_only(self):
        obj=self.source('none');mesh=obj.data
        coords=[tuple(v.co) for v in mesh.vertices];faces=[tuple(f.vertices) for f in mesh.polygons]
        faces[0]=tuple(reversed(faces[0]))
        mesh.clear_geometry();mesh.from_pydata(coords,[],faces);mesh.update();bpy.context.view_layer.update()
        before=connectors.fingerprint(mesh,topology=True);self.curve()
        parts=workflow.build(bpy.context,self.s)
        self.assertAlmostEqual(sum(geo.mesh_metrics(o.data)['volume'] for o in parts),8000,places=3)
        self.assertTrue(all(geo.mesh_metrics(o.data)['nonmanifold']==0 for o in parts))
        self.assertEqual(connectors.fingerprint(mesh,topology=True),before)
    def test_15_wrong_closed_boolean_result_is_rejected_and_input_restored(self):
        obj=self.source('none');before=connectors.fingerprint(obj.data,topology=True)
        bm=bmesh.new();bmesh.ops.create_cube(bm,size=1);tool_mesh=bpy.data.meshes.new('Small socket');bm.to_mesh(tool_mesh);bm.free()
        tool=bpy.data.objects.new('Small socket',tool_mesh);bpy.context.scene.collection.objects.link(tool)
        created=[]
        def truncated(*args,**kwargs):
            bm=bmesh.new();bmesh.ops.create_cube(bm,size=.1)
            mesh=bpy.data.meshes.new('Incorrect tiny result');bm.to_mesh(mesh);bm.free();created.append(mesh.name)
            return mesh
        proxy=NS(data=NS(meshes=NS(new_from_object=truncated,remove=bpy.data.meshes.remove)))
        with patch.object(workflow,'bpy',proxy),self.assertRaisesRegex(geo.GeometryError,'объём детали'):
            workflow.boolean_result(obj,tool,bpy.context,'DIFFERENCE')
        self.assertTrue(created);self.assertTrue(all(name not in bpy.data.meshes for name in created))
        self.assertEqual(connectors.fingerprint(obj.data,topology=True),before)
        self.assertFalse(obj.modifiers)
    def test_16_grazing_ray_does_not_reject_a_point_inside_convex_skin(self):
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=10)
        mesh=bpy.data.meshes.new('Containment sphere');bm.to_mesh(mesh);bm.free()
        tree=geo.mesh_bvh(mesh);eps=geo.extent(mesh)*1e-7
        p=Vector((5.125905990600586,-8.543281555175781,.0018832865171134472))
        nearest,normal,_,distance=tree.find_nearest(p)
        self.assertLess((p-nearest).dot(normal),-eps*8)
        self.assertTrue(connectors.inside(tree,p,eps))
        self.assertFalse(connectors.inside(tree,nearest+normal*.01,eps))


result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SkinPreparation))
(ROOT/'test_results'/'meshprep.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Skin preparation checks failed')
