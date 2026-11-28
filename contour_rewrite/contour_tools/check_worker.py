# SPDX-License-Identifier: GPL-3.0-or-later
"""Private background Blender process for exact seam checks. No user files."""
import array
import json
import os
import re
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import time


def atomic_json(path,value):
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,separators=(',',':')),encoding='utf-8')
    os.replace(temporary,path)


def write_mesh(mesh,path):
    """Bulk RNA reads, once per draw session, before point input starts."""
    coords=array.array('f',[0.])* (len(mesh.vertices)*3)
    indices=array.array('I',[0])*len(mesh.loops)
    starts=array.array('I',[0])*len(mesh.polygons);counts=array.array('I',[0])*len(mesh.polygons)
    mesh.vertices.foreach_get('co',coords);mesh.loops.foreach_get('vertex_index',indices)
    mesh.polygons.foreach_get('loop_start',starts);mesh.polygons.foreach_get('loop_total',counts)
    with path.open('wb') as stream:
        stream.write(struct.pack('<4sIII',b'SPW1',len(mesh.vertices),len(mesh.loops),len(mesh.polygons)))
        for values in (coords,indices,starts,counts):values.tofile(stream)


def read_mesh(path):
    import bpy
    with path.open('rb') as stream:
        magic,vertices,loops,polygons=struct.unpack('<4sIII',stream.read(16))
        if magic!=b'SPW1':raise ValueError('Invalid source snapshot')
        coords=array.array('f');coords.fromfile(stream,vertices*3)
        indices=array.array('I');indices.fromfile(stream,loops)
        starts=array.array('I');starts.fromfile(stream,polygons)
        counts=array.array('I');counts.fromfile(stream,polygons)
    mesh=bpy.data.meshes.new('SlicePin seam check')
    mesh.from_pydata(list(zip(coords[0::3],coords[1::3],coords[2::3])),[],
                     [list(indices[start:start+count]) for start,count in zip(starts,counts)])
    mesh.update();return mesh


class Validator:
    def __init__(self,mesh):
        import bpy
        self.base=Path(bpy.app.tempdir or tempfile.gettempdir()).resolve()
        self.directory=Path(tempfile.mkdtemp(prefix='slicepin-check-',dir=self.base)).resolve()
        self.process=None;self.log=None;self.last_response=None
        try:write_mesh(mesh,self.directory/'source.bin')
        except Exception:
            self.close();raise

    def start(self):
        import bpy
        if self.process and self.process.poll() is None:return
        if self.log:self.log.close()
        self.log=(self.directory/'worker.log').open('ab')
        self.process=subprocess.Popen([bpy.app.binary_path,'--background','--factory-startup','--disable-autoexec','--threads','1',
                                       '--python-exit-code','1','--python',str(Path(__file__).resolve()),'--',str(self.directory)],
                                      stdin=subprocess.DEVNULL,stdout=self.log,stderr=subprocess.STDOUT,
                                      creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))

    def submit(self,revision,loops,mode,smoothing,kind,seed):
        self.start()
        atomic_json(self.directory/'request.json',{'revision':revision,'loops':[[list(p) for p in loop] for loop in loops],
                                                  'mode':mode,'smoothing':smoothing,'kind':kind,'seed':list(seed) if seed is not None else None})

    def poll(self,expected_revision=None):
        path=self.directory/'response.json'
        if path.exists():
            stamp=path.stat().st_mtime_ns
            if stamp!=self.last_response:
                if expected_revision is not None:
                    with path.open(encoding='utf-8') as stream:prefix=stream.read(128)
                    revision=re.search(r'"revision":\s*(\d+)',prefix)
                    if revision and int(revision[1])!=expected_revision:
                        self.last_response=stamp;return {'revision':int(revision[1])}
                value=json.loads(path.read_text(encoding='utf-8'));self.last_response=stamp;return value
        if self.process and self.process.poll() is not None:
            raise RuntimeError('Фоновая проверка завершилась. Enter — проверить стык при завершении.')
        return None

    def close(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=.5)
        self.process=None
        if self.log:self.log.close();self.log=None
        # Only this session's resolved temporary directory may be removed.
        directory=self.directory.resolve()
        if directory.parent==self.base and directory.name.startswith('slicepin-check-') and not directory.is_symlink():
            shutil.rmtree(directory,ignore_errors=True)


def main(directory):
    import importlib,importlib.util
    import sys
    package=Path(__file__).resolve().parent
    spec=importlib.util.spec_from_file_location('_slicepin_checker',package/'__init__.py',submodule_search_locations=[str(package)])
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    from mathutils import Vector
    feedback=sys.modules[spec.name+'.feedback']
    spatial=importlib.import_module(spec.name+'.volume_caps')
    mesh=read_mesh(directory/'source.bin');preview=None;last_revision=None;last_activity=time.monotonic()
    while time.monotonic()-last_activity<90:
        path=directory/'request.json'
        if not path.exists():time.sleep(.03);continue
        request=json.loads(path.read_text(encoding='utf-8'))
        if request['revision']==last_revision:time.sleep(.03);continue
        last_revision=request['revision'];last_activity=time.monotonic()
        if preview is None:
            preview=feedback.LivePreview(mesh,request['mode'],request['smoothing'],request['kind'],
                                         seed=Vector(request['seed']) if request['seed'] is not None else None)
        preview.update([[Vector(p) for p in loop] for loop in request['loops']])
        def cancelled():
            try:return json.loads(path.read_text(encoding='utf-8'))['revision']!=last_revision
            except OSError:return True
        spatial.CANCEL_TEST=cancelled
        try:preview.validate(force=True)
        except InterruptedError:last_activity=time.monotonic();continue
        # A multi-contour finish prepares each contact separately. Verify that
        # path too, rather than giving approval only to the jointly refined rim.
        if preview.checked and request['kind']=='SURFACE' and len(preview.loops)>1:
            from_module=sys.modules[spec.name+'.geometry'];caps=sys.modules[spec.name+'.caps']
            aborted=False
            for loop in preview.loops:
                bm=None
                try:
                    bm,routes,groups=from_module.surface_graph(mesh,[loop],require_split=False,
                                                          smoothing=[request['smoothing']],modes=[request['mode']])
                    caps.for_graph(mesh,bm,routes[0],groups)
                except InterruptedError:aborted=True;break
                except (ValueError,RuntimeError) as error:preview.failure(error,loop);break
                finally:
                    if bm is not None:bm.free()
            if aborted:last_activity=time.monotonic();continue
        if cancelled():last_activity=time.monotonic();continue
        atomic_json(directory/'response.json',{'revision':last_revision,'checked':preview.checked,'error':preview.error,'reason':preview.reason,
                                              'surface':[[list(p) for p in tri] for tri in preview.surface],
                                              'red':[[list(p) for p in tri] for tri in preview.red],
                                              'edges':[[list(p) for p in edge] for edge in preview.edges]})
        last_activity=time.monotonic()
    import bpy
    bpy.data.meshes.remove(mesh)


if __name__=='__main__':
    import sys
    main(Path(sys.argv[sys.argv.index('--')+1]).resolve())
