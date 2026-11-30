# SPDX-License-Identifier: GPL-3.0-or-later
"""Live contact sketches and geometric error locations, without live booleans."""
from time import perf_counter
import bpy
from mathutils import Matrix,Vector
from mathutils.geometry import tessellate_polygon
from . import geometry as geo

_handler=None


def triangles(polygons):
    output=[]
    for face in polygons:
        if len(face)<3:continue
        for tri in tessellate_polygon([list(face)]):
            output.append(tuple(face[v].copy() if isinstance(v,int) else v.copy() for v in tri))
    return output


def patch_triangles(patch):
    return triangles([[patch[0][i] for i in face] for face in patch[1]]) if patch else []


def draft_patch(loop):
    """Native triangulation only: no relaxation grid in the mouse handler."""
    from .caps import check_patch
    faces=[]
    for tri in tessellate_polygon([loop]):
        faces.append(tuple(v if isinstance(v,int) else next(i for i,p in enumerate(loop) if p==v) for v in tri))
    if not faces:
        raise geo.GeometryError('Поставьте ещё одну точку вне прямой линии',segments=list(zip(loop,loop[1:]+loop[:1])))
    return check_patch((loop,faces,len(loop)))


def contained_draft(patch,tree,epsilon):
    """Never display a provisional bridge over air as a filled cut surface."""
    from .connectors import inside
    output=[];cache={}
    def allowed(p):
        key=tuple(p)
        if key not in cache:cache[key]=tree.find_nearest(p)[3]<=epsilon*8 or inside(tree,p,epsilon)
        return cache[key]
    for tri in patch_triangles(patch):
        probes=[sum(tri,Vector())/3]+[(tri[i]+tri[(i+1)%3])*.5 for i in range(3)]
        if all(allowed(p) for p in probes):output.append(tri)
    return output


def issue_geometry(error,mesh,tree=None,fallback=()):
    """Highlight the reported failure and nearby source faces, never every face."""
    segments=list(getattr(error,'segments',()))
    polygons=list(getattr(error,'polygons',()))
    if not segments and not polygons and fallback:
        segments=list(zip(fallback,fallback[1:]+fallback[:1]))
    if mesh and segments:
        tree=tree or geo.mesh_bvh(mesh)
        indices=set()
        for a,b in segments:
            for i in range(9):
                hit=tree.find_nearest(a.lerp(b,i/8))
                if hit[2] is not None:indices.add(hit[2])
        polygons.extend(tuple(mesh.vertices[i].co.copy() for i in mesh.polygons[f].vertices)
                        for f in indices if f<len(mesh.polygons))
    return triangles(polygons),segments


def clear(item):
    if item.diagnostic:
        from .workflow import remove_object
        remove_object(item.diagnostic);item.diagnostic=None


def prepare_item(context,item,verified=None):
    if item.kind=='SURFACE':
        from .caps import prepare
        return prepare(context,item,verified=verified)
    if item.kind!='GROOVE':return
    from .pocketpreview import prepare
    try:return prepare(context,item)
    except (ValueError,RuntimeError) as error:
        if item.surface:item.surface['contour_pocket_invalid']=True
        item.surface_error=str(error);mark(context,item,error);raise


def mark(context,item,error,mesh=None):
    from .actions import helpers_collection,tag_helper
    from .workflow import outlines_world
    owned=mesh is None
    if owned:mesh=geo.snapshot(item.source,context.evaluated_depsgraph_get())
    try:
        ring=outlines_world(item) if item.helper else []
        faces,segments=issue_geometry(error,mesh,fallback=ring)
        inverse=item.source.matrix_world.inverted()
        coords=[];indices=[]
        for tri in faces:
            indices.append(tuple(range(len(coords),len(coords)+3)));coords.extend(inverse@p for p in tri)
        edges=[]
        for a,b in segments:
            edges.append((len(coords),len(coords)+1));coords.extend((inverse@a,inverse@b))
        data=bpy.data.meshes.new(item.name+' · проблемные полигоны')
        data.from_pydata(coords,edges,indices);data.update()
        if item.diagnostic:
            obj=item.diagnostic;old=obj.data;obj.data=data
            if not old.users:bpy.data.meshes.remove(old)
        else:
            obj=bpy.data.objects.new(item.name+' · требуется правка',data)
            helpers_collection(context,context.scene.contour_settings).objects.link(obj)
            obj.parent=item.source;obj.matrix_parent_inverse=Matrix.Identity(4);obj.matrix_basis=Matrix.Identity(4)
            tag_helper(obj,context.scene.contour_settings);item.diagnostic=obj
        obj['contour_diagnostic']=True
        obj['contour_reason']=getattr(error,'reason','')
        obj['contour_problem_segments']=len(segments)
        obj.display_type='WIRE';obj.hide_select=True;obj.hide_set(False)
        obj.color=(1,.06,.03,1)
        return obj
    finally:
        if owned:bpy.data.meshes.remove(mesh)


def draw_geometry(surface,red,edges,checked=True):
    import gpu
    from gpu_extras.batch import batch_for_shader
    if not surface and not red and not edges:return
    depth=gpu.state.depth_test_get();blend=gpu.state.blend_get()
    gpu.state.depth_test_set('NONE');gpu.state.blend_set('ALPHA')
    try:
        shader=gpu.shader.from_builtin('UNIFORM_COLOR')
        color=(.15,.72,.9,.25) if checked else (.6,.63,.67,.16)
        for tris,color in ((surface,color),(red,(1,.045,.025,.65))):
            if tris:
                shader.bind();shader.uniform_float('color',color)
                batch_for_shader(shader,'TRIS',{'pos':[p for tri in tris for p in tri]}).draw(shader)
        if edges:
            shader=gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
            shader.bind();shader.uniform_float('viewportSize',gpu.state.viewport_get()[2:])
            shader.uniform_float('lineWidth',3.5);shader.uniform_float('color',(1,.08,.04,1))
            batch_for_shader(shader,'LINES',{'pos':[p for edge in edges for p in edge]}).draw(shader)
    finally:
        gpu.state.depth_test_set(depth);gpu.state.blend_set(blend)


def draw_saved():
    settings=getattr(bpy.context.scene,'contour_settings',None)
    if not settings:return
    from .projections import world_matrix
    for item in settings.outlines:
        if item.enabled and item.kind=='GROOVE':
            from .pocketpreview import draw
            draw(item)
        obj=item.diagnostic
        if not item.enabled or not item.surface_error or not obj or obj.hide_get():continue
        matrix=world_matrix(obj);data=obj.data
        coords=[matrix@v.co for v in data.vertices]
        draw_geometry([],triangles([[coords[i] for i in p.vertices] for p in data.polygons]),
                      [(coords[e.vertices[0]],coords[e.vertices[1]]) for e in data.edges if e.is_loose])


class LivePreview:
    """Immediate draft; revision-matched exact checks in a background process."""
    def __init__(self,mesh,mode='LINE',smoothing=8,kind='SURFACE',tree=None,seed=None):
        self.mesh=mesh;self.tree=tree or geo.mesh_bvh(mesh);self.mode=mode;self.smoothing=smoothing
        self.kind=kind;self.seed=seed
        self.scale=geo.extent(mesh);self.signature=None;self.loops=[]
        from .connectors import fingerprint
        self.mesh_digest=fingerprint(mesh,topology=True);self.patches=[];self.prepared_skin=None
        self.surface=[];self.red=[];self.edges=[];self.error='';self.reason='';self.checked=False
        self.changed=0.;self.duration=0.;self.pending=False;self.draft_cache={}
        self.revision=0;self.submitted=-1;self.worker=None;self.async_failed=False
        self.progress=(0,'Подготовка')
        self.message='Поставьте три точки для предпросмотра стыка'

    def touch(self):
        self.changed=perf_counter()

    def enable_async(self):
        try:
            from .check_worker import Validator
            self.worker=Validator(self.mesh)
        except (OSError,RuntimeError,ValueError):
            self.async_failed=True
            self.message='Фоновая проверка недоступна. Enter — проверить при завершении.'

    def close(self):
        if self.worker:self.worker.close();self.worker=None

    def poll_async(self,immediate=False):
        if not self.pending:return False
        try:
            if self.submitted!=self.revision:
                if not immediate and perf_counter()-self.changed<.12:
                    return False
                self.worker.submit(self.revision,self.loops,self.mode,self.smoothing,self.kind,self.seed)
                self.submitted=self.revision
            stage=self.worker.poll_progress(self.revision)
            changed=stage is not None and stage!=self.progress
            if changed:self.progress=stage
            result=self.worker.poll(self.revision)
            if result and result['revision']==self.revision:
                self.patches=[([Vector(p) for p in patch[0]],[tuple(f) for f in patch[1]],patch[2])
                              for patch in result.get('patches',[])]
                self.surface=[tuple(Vector(p) for p in tri) for tri in result['surface']]
                if self.patches and not self.surface:
                    self.surface=[tri for patch in self.patches for tri in patch_triangles(patch)]
                self.red=[tuple(Vector(p) for p in tri) for tri in result['red']]
                self.edges=[tuple(Vector(p) for p in edge) for edge in result['edges']]
                self.checked=result['checked'];self.error=result['error'];self.reason=result.get('reason','');self.pending=False
                if self.checked:self.progress=(100,'Проверено')
                self.message=self.error or 'Граница и стык проверены'
                return True
        except (OSError,ValueError,RuntimeError) as error:
            self.close();self.async_failed=True;self.pending=False;self.checked=False
            self.message='Фоновая проверка недоступна. Enter — проверить при завершении.'
            return True
        return changed

    def failure(self,error,fallback=()):
        self.patches=[]
        self.error=str(error);self.checked=False;self.message=self.error
        self.reason=getattr(error,'reason','')
        self.red,self.edges=issue_geometry(error,self.mesh,self.tree,fallback)
        if getattr(error,'patch',None):self.surface=contained_draft(error.patch,self.tree,self.scale*1e-7)

    def restore(self,item):
        """Opening the editor must show the saved shape/error until a real edit."""
        from .projections import world_matrix
        from .caps import check_patch,validate
        self.pending=False;self.checked=False
        obj=item.surface
        if obj and obj.get('contour_contact_patch'):
            matrix=world_matrix(obj)
            patch=([matrix@v.co for v in obj.data.vertices],
                   [tuple(f.vertices) for f in obj.data.polygons],obj['contour_boundary_count'])
            self.surface=patch_triangles(patch)
            try:
                check_patch(patch)
                if obj.get('contour_deformed'):validate(self.mesh,patch)
            except (ValueError,RuntimeError) as error:
                self.failure(error);return
        if item.surface_error:
            self.error=item.surface_error;self.message=self.error
            if item.diagnostic:
                self.reason=item.diagnostic.get('contour_reason','')
                data=item.diagnostic.data;matrix=world_matrix(item.diagnostic)
                coords=[matrix@v.co for v in data.vertices]
                self.red=triangles([[coords[i] for i in f.vertices] for f in data.polygons])
                self.edges=[tuple(coords[i] for i in e.vertices) for e in data.edges if e.is_loose]
            else:self.failure(geo.GeometryError(item.surface_error),self.loops[-1] if self.loops else [])
        elif not self.error:self.message='Сохранённая поверхность стыка'

    def update(self,loops):
        signature=tuple(tuple(tuple(p) for p in loop) for loop in loops)
        if signature==self.signature:return False
        self.revision+=1
        self.signature=signature;self.loops=[[Vector(p) for p in loop] for loop in loops if len(loop)>=3]
        self.surface=[];self.red=[];self.edges=[];self.error='';self.reason='';self.checked=False
        self.patches=[]
        self.changed=perf_counter();self.pending=bool(self.loops)
        self.progress=(0,'Подготовка')
        self.message='Эскиз стыка · идёт проверка' if self.loops else 'Поставьте три точки для предпросмотра стыка'
        self.draft_cache={key:value for key,value in self.draft_cache.items() if key in signature}
        for loop in self.loops:
            try:
                geo.validate_simple_loop(loop,self.scale*1e-7)
            except geo.GeometryError as error:
                self.failure(error,loop);break
            key=tuple(tuple(p) for p in loop)
            try:
                patch=self.draft_cache.get(key)
                if patch is None:
                    patch=draft_patch(loop)
                    self.draft_cache[key]=patch
                self.surface.extend(contained_draft(patch,self.tree,self.scale*1e-7))
            except (ValueError,RuntimeError):
                # A flat draft can fold over a valid 3D outline. Let the exact
                # surface check decide whether the contour needs correction.
                continue
        return True

    def validate(self,force=False,immediate=False):
        if self.worker and not force:return self.poll_async(immediate)
        if not self.pending:return False
        if not force and perf_counter()-self.changed<max(.65,min(1.5,self.duration*3)):return False
        self.pending=False
        # Headless/synchronous fallback only; interactive sessions use the
        # worker branch above, including dense meshes and long contours.
        if not force and (len(self.mesh.polygons)>2000 or sum(map(len,self.loops))>64 or self.duration>.035):
            if not self.error:self.message='Предпросмотр стыка · точная проверка при завершении'
            return True
        start=perf_counter();bm=None
        try:
            from . import progress
            progress.report(7,'Подготовка сетки')
            if self.kind=='GROOVE':
                from .pockets import region_group
                surface=[]
                for loop in self.loops:
                    bm,routes,groups=geo.surface_graph(self.mesh,[loop],require_split=True,modes=[self.mode])
                    region,_=region_group(bm,routes,groups,self.seed)
                    surface.extend(triangles([[v.co for v in bm.faces[i].verts] for i in region]))
                    bm.free();bm=None
                self.surface=surface
            else:
                progress.report(9,'Подготовка топологии')
                if self.mode=='LINE' and self.prepared_skin is None:
                    from .linecuts import EmbeddedSkin
                    self.prepared_skin=EmbeddedSkin.from_mesh(self.mesh,self.scale)
                with progress.span(12,40):
                    bm,routes,groups=geo.surface_graph(self.mesh,self.loops,require_split=True,
                                              smoothing=[self.smoothing]*len(self.loops),modes=[self.mode]*len(self.loops),
                                              prepared_skin=self.prepared_skin if self.mode=='LINE' else None)
                geo.seam_owners(bm,routes,groups)
                progress.report(42,'Граница построена')
                from .caps import for_graph
                surface=[];self.patches=[]
                for index,route in enumerate(routes):
                    with progress.span(42+53*index/len(routes),42+53*(index+1)/len(routes)):
                        patch=for_graph(self.mesh,bm,route,groups)
                    self.patches.append(patch)
                    surface.extend(patch_triangles(patch))
                self.surface=surface
            self.red=[];self.edges=[];self.error='';self.reason='';self.checked=True
            self.message='Граница и стык проверены'
        except (ValueError,RuntimeError) as error:
            self.failure(error,self.loops[-1] if self.loops else [])
        finally:
            if bm is not None:bm.free()
            self.duration=perf_counter()-start
        return True

    def verified(self,index):
        """Only the accepted current revision can be reused by Finish."""
        if self.kind!='SURFACE' or not self.checked or self.pending or self.error:return None
        patches=getattr(self,'patches',[])
        if index>=len(patches) or index>=len(self.loops):return None
        from .caps import SURFACE_ALGORITHM
        return {'patch':patches[index],'loop':[p.copy() for p in self.loops[index]],
                'mesh_digest':self.mesh_digest,'mode':self.mode,'smoothing':self.smoothing,
                'algorithm':SURFACE_ALGORITHM,'scale':self.scale}

    def draw(self):draw_geometry(self.surface,self.red,self.edges,self.checked)


def register():
    global _handler
    if not bpy.app.background and _handler is None:
        _handler=bpy.types.SpaceView3D.draw_handler_add(draw_saved,(),'WINDOW','POST_VIEW')


def unregister():
    global _handler
    if _handler is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handler,'WINDOW');_handler=None
