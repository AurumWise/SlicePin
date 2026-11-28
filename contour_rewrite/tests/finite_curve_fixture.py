"""A closed extruded Cyrillic Ш: three stems joined only at the bottom."""
import bpy,bmesh


def letter_sha():
    outline=[(-8,-8),(8,-8),(8,8),(5,8),(5,-5),(1.5,-5),(1.5,8),
             (-1.5,8),(-1.5,-5),(-5,-5),(-5,8),(-8,8)]
    n=len(outline);verts=[(x,y,z) for z in (-2,2) for x,y in outline]
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    mesh=bpy.data.meshes.new('Three stems QA');mesh.from_pydata(verts,[],faces)
    bm=bmesh.new();bm.from_mesh(mesh)
    bmesh.ops.triangulate(bm,faces=list(bm.faces));bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.to_mesh(mesh);bm.free();mesh.update()
    return mesh
