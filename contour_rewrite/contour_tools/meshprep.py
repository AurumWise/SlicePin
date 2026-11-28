# SPDX-License-Identifier: GPL-3.0-or-later
"""Remove exact redundant skin faces on a disposable BMesh, without welding."""
import bmesh


def remove_duplicate_faces(bm):
    bm.verts.index_update()
    first={};duplicates={}
    for face in bm.faces:
        ids=[v.index for v in face.verts];i=ids.index(min(ids));ids=ids[i:]+ids[:i]
        forward=tuple(ids);backward=(ids[0],*reversed(ids[1:]))
        key=min(forward,backward)
        if key in first:duplicates.setdefault(key,[first[key]]).append(face)
        else:first[key]=face
    del first
    removed=[];pairs=0;repeated=0;affected=set()
    for faces in duplicates.values():
        positive=[];negative=[]
        for face in faces:
            ids=[v.index for v in face.verts];i=ids.index(min(ids));ids=ids[i:]+ids[:i]
            (positive if tuple(ids)==min(tuple(ids),(ids[0],*reversed(ids[1:]))) else negative).append(face)
        paired=min(len(positive),len(negative));pairs+=paired
        cancelled=positive[:paired]+negative[:paired]
        redundant=positive[paired+1:]+negative[paired+1:]
        removed.extend(cancelled+redundant);repeated+=len(redundant)
        affected.update(e for face in cancelled+redundant for e in face.edges)
    if removed:
        bmesh.ops.delete(bm,geom=removed,context='FACES_ONLY')
        wires=[e for e in affected if e.is_valid and not e.link_faces]
        if wires:bmesh.ops.delete(bm,geom=wires,context='EDGES')
    bm.normal_update()
    return {'cancelled_pairs':pairs,'repeated_faces':repeated,'removed_faces':len(removed)}


def triangulate_skin(bm):
    # Remove repeated polygons before their triangulations choose different
    # diagonals, then cancel triangles coinciding with an adjacent polygon.
    before=remove_duplicate_faces(bm)
    bmesh.ops.triangulate(bm,faces=list(bm.faces))
    after=remove_duplicate_faces(bm)
    return {key:before[key]+after[key] for key in before}
