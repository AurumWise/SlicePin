"""A small closed C-shaped tube with a loop folding in every flat preview."""
import math,bpy
from mathutils import Vector


def curved_tube():
    segments=32;sides=24;positions=[];faces=[]
    for i in range(segments+1):
        theta=-2.5+5*i/segments
        for j in range(sides):
            phi=math.tau*j/sides;r=10+2*math.cos(phi)
            positions.append((r*math.cos(theta),r*math.sin(theta),2*math.sin(phi)))
    def vertex(i,j):return i*sides+j%sides
    for i in range(segments):
        for j in range(sides):faces.append((vertex(i,j),vertex(i+1,j),vertex(i+1,j+1),vertex(i,j+1)))
    for i,reverse in ((0,False),(segments,True)):
        center=len(positions);positions.append((10*math.cos(-2.5+5*i/segments),10*math.sin(-2.5+5*i/segments),0))
        for j in range(sides):
            face=(center,vertex(i,j+1),vertex(i,j));faces.append(face[::-1] if reverse else face)
    # Consistent normals are normalized by the caller's BMesh.
    mesh=bpy.data.meshes.new('C-shaped solid QA');mesh.from_pydata(positions,[],faces);mesh.update()
    import bmesh
    bm=bmesh.new();bm.from_mesh(mesh);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(mesh);bm.free()
    path=[vertex(i,6) for i in range(segments+1)]+[vertex(segments,j) for j in range(5,-7,-1)]
    path+=[vertex(i,-6) for i in range(segments-1,-1,-1)]+[vertex(0,j) for j in range(-5,6)]
    return mesh,[Vector(positions[i]) for i in path]
