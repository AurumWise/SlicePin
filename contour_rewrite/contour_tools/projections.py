# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera-aligned open strokes and closed solids for projected partitions."""
from mathutils import Vector
import bmesh
import bpy
from .geometry import GeometryError


def world_matrix(obj):
    return (world_matrix(obj.parent) @ obj.matrix_parent_inverse @ obj.matrix_basis
            if obj.parent else obj.matrix_world.copy())


def source_corners(source):
    return [source.matrix_world @ Vector(c) for c in source.bound_box]


def finite_plane(item):
    return item.kind=='PLANE' and len(getattr(item,'points',()))>=2


def frame(item, points):
    matrix = world_matrix(item.helper)
    right = (matrix.to_3x3() @ Vector(item.view_right)).normalized()
    up = matrix.to_3x3() @ Vector(item.view_up)
    up = (up-right*up.dot(right)).normalized()
    direction = right.cross(up).normalized()
    wanted = matrix.to_3x3() @ Vector(item.view_direction)
    if direction.dot(wanted) < 0:
        direction.negate()
    camera = matrix @ Vector(item.camera_origin)
    origin = sum(points, Vector())/len(points)
    return origin, right, up, direction, camera


def segment_cross(a,b,c,d,eps=1e-8):
    def cross(x,y):return x.x*y.y-x.y*y.x
    ab,cd=b-a,d-c
    denominator=cross(ab,cd)
    if abs(denominator)<eps:return False
    t,u=cross(c-a,cd)/denominator,cross(c-a,ab)/denominator
    return eps<t<1-eps and eps<u<1-eps


def validate_open(points):
    if len(points)<2:
        raise GeometryError("Проведите штрих через модель")
    for i in range(len(points)-1):
        if (points[i+1]-points[i]).length<1e-9:
            raise GeometryError("В штрихе совпадают соседние точки")
        for j in range(i+2,len(points)-1):
            if segment_cross(points[i],points[i+1],points[j],points[j+1]):
                raise GeometryError("Криволинейный штрих пересекает сам себя")


def xy_projection(item,points,source):
    from .data import millimeters
    points=simplify_stroke(points,millimeters(bpy.context.scene,item.curve_tolerance_mm))
    origin,u,v,direction,camera=frame(item,points)
    path=[Vector(((p-origin).dot(u),(p-origin).dot(v))) for p in points]
    validate_open(path)
    corners=source_corners(source)
    bounds=[Vector(((p-origin).dot(u),(p-origin).dot(v))) for p in corners]
    return origin,u,v,direction,camera,path,corners,bounds


def simplify_stroke(points,tolerance):
    """Douglas–Peucker with a bounded world-space distance to the cut stroke."""
    from .geometry import segment_distance
    if len(points)<3 or tolerance<=0:return points
    keep={0,len(points)-1};stack=[(0,len(points)-1)]
    while stack:
        a,b=stack.pop()
        if b-a<2:continue
        distance,index=max((segment_distance(points[i],points[a],points[b]),i) for i in range(a+1,b))
        if distance>tolerance:
            keep.add(index);stack.extend(((a,index),(index,b)))
    return [points[i] for i in sorted(keep)]


def depth_vertices(points, item, frame_values, corners):
    origin,u,v,direction,camera=frame_values
    span=max((a-b).length for a in corners for b in corners)
    depths=[(p-origin).dot(direction) for p in corners]
    near,far=min(depths)-span*.2,max(depths)+span*.2
    layers=[]
    for depth in (near,far):
        layer=[]
        for p in points:
            world=origin+u*p.x+v*p.y
            if item.perspective:
                ray=(world-camera).normalized()
                divisor=ray.dot(direction)
                if abs(divisor)<1e-6:
                    raise GeometryError("Штрих вышел за допустимую перспективную проекцию")
                world=camera+ray*((depth+(origin-camera).dot(direction))/divisor)
            else:
                world+=direction*depth
            layer.append(world)
        layers.append(layer)
    return layers


def curtain(item, points, source):
    values=xy_projection(item,points,source)
    origin,u,v,d,camera,path,corners,_=values
    near,far=depth_vertices(path,item,(origin,u,v,d,camera),corners)
    faces=[(i,i+1,i+1+len(path),i+len(path)) for i in range(len(path)-1)]
    return near+far,faces


def partition_outline(item, points, source):
    """Enclose one side of a stroke outside the projected object's bounds."""
    origin,u,v,d,camera,path,corners,bounds=xy_projection(item,points,source)
    lo=Vector((min(p.x for p in bounds),min(p.y for p in bounds)))
    hi=Vector((max(p.x for p in bounds),max(p.y for p in bounds)))
    def inside(p):return lo.x<p.x<hi.x and lo.y<p.y<hi.y
    # Extend both ends even when the user begins in empty space inside the
    # object's overall bounding box (for example between a dog's legs).
    margin=max((hi-lo).length,1.)
    rect_lo=Vector((min(lo.x,*(p.x for p in path))-margin,
                    min(lo.y,*(p.y for p in path))-margin))
    rect_hi=Vector((max(hi.x,*(p.x for p in path))+margin,
                    max(hi.y,*(p.y for p in path))+margin))
    w,h=rect_hi.x-rect_lo.x,rect_hi.y-rect_lo.y

    def extend(point,direction):
        choices=[]
        for axis in (0,1):
            if abs(direction[axis])>1e-12:
                wall=rect_hi[axis] if direction[axis]>0 else rect_lo[axis]
                choices.append((wall-point[axis])/direction[axis])
        return point+direction*min(t for t in choices if t>=0)

    a=extend(path[0],(path[0]-path[1]).normalized())
    b=extend(path[-1],(path[-1]-path[-2]).normalized())
    line=[a]+path+[b]
    validate_open(line)
    def perimeter(p):
        x,y=p.x-rect_lo.x,p.y-rect_lo.y
        eps=margin*1e-5
        if abs(y)<eps:return x
        if abs(x-w)<eps:return w+y
        if abs(y-h)<eps:return w+h+(w-x)
        return 2*w+h+(h-y)
    perimeter_length=2*(w+h)
    pa,pb=perimeter(a),perimeter(b)
    if abs(pa-pb)<margin*1e-7:
        raise GeometryError("Концы кривой возвращаются на одну границу; проведите через модель")
    rect=[rect_lo,Vector((rect_hi.x,rect_lo.y)),rect_hi,Vector((rect_lo.x,rect_hi.y))]
    corners_with_t=[(0.,rect[0]),(w,rect[1]),(w+h,rect[2]),(2*w+h,rect[3])]
    arc=sorted((((t-pb)%perimeter_length,p) for t,p in corners_with_t),key=lambda x:x[0])
    travel=(pa-pb)%perimeter_length
    polygon=line+[p.copy() for distance,p in arc if 1e-8<distance<travel-1e-8]
    # A valid simple screen polygon is essential; a folded cutter is rejected.
    closed=polygon+[polygon[0]]
    validate_open(closed)
    return origin,u,v,d,camera,polygon,corners


def partition_volume(item, points, source):
    origin,u,v,d,camera,polygon,corners=partition_outline(item,points,source)
    near,far=depth_vertices(polygon,item,(origin,u,v,d,camera),corners)
    n=len(polygon)
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    mesh=bpy.data.meshes.new("Контур · проекционный объём")
    mesh.from_pydata(near+far,[],faces)
    bm=bmesh.new()
    try:
        bm.from_mesh(mesh)
        bmesh.ops.triangulate(bm,faces=list(bm.faces))
        bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
        bm.to_mesh(mesh)
    finally:bm.free()
    mesh.update()
    return mesh
