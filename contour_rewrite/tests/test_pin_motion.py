"""Hold/release transaction tests with real pins and deterministic viewport math."""
import sys,math,json,unittest
from pathlib import Path
from types import SimpleNamespace,MethodType
import bpy,bmesh
from mathutils import Vector,Quaternion,Matrix
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import contour_tools
from contour_tools import actions,caps,connectors,pinmotion,workflow,geometry as geo
contour_tools.register();bpy.context.scene.unit_settings.system='NONE'

class Area:
    type='VIEW_3D';regions=[]
    def header_text_set(self,text):self.header=text
    def tag_redraw(self):pass

class PinMotion(unittest.TestCase):
    def setUp(self):
        for obj in list(bpy.data.objects):bpy.data.objects.remove(obj,do_unlink=True)
        self.s=bpy.context.scene.contour_settings;self.s.outlines.clear();self.s.owner_id='';self.s.mode='SURFACE'
        self.s.surface_cut_mode='LINE';self.s.connector_enabled=True;self.s.connector_auto_size=True
        bm=bmesh.new();bmesh.ops.create_uvsphere(bm,u_segments=32,v_segments=16,radius=10)
        mesh=bpy.data.meshes.new('motion sphere');bm.to_mesh(mesh);bm.free()
        source=bpy.data.objects.new('motion sphere',mesh);bpy.context.scene.collection.objects.link(source)
        self.s.source=source;bpy.context.view_layer.objects.active=source;source.select_set(True);bpy.context.view_layer.update()
        self.item=actions.add_outline(bpy.context,self.s,[Vector((10*math.cos(i*math.tau/32),10*math.sin(i*math.tau/32),0)) for i in range(32)])
        caps.prepare(bpy.context,self.item);self.pin=self.item.pins[0]
        utils=pinmotion.view3d_utils
        self.old=(utils.region_2d_to_location_3d,utils.location_3d_to_region_2d)
        utils.region_2d_to_location_3d=lambda region,rv,xy,depth:Vector(((xy[0]-100)/10,(xy[1]-100)/10,depth.z))
        utils.location_3d_to_region_2d=lambda region,rv,p:Vector((p.x*10+100,p.y*10+100))
    def tearDown(self):
        pinmotion.view3d_utils.region_2d_to_location_3d,pinmotion.view3d_utils.location_3d_to_region_2d=self.old
        for session in list(actions.SESSIONS):session.cleanup()
    def session(self,key,last=(100,100)):
        session=type('TestSession',(),{})()
        session.key=key;session.item=self.item;session.pin=self.pin;session.original=self.pin.preview.matrix_basis.copy()
        session.axis=None;session.last=Vector(last);session.area=Area();session.region=SimpleNamespace(type='WINDOW')
        session.rv3d=SimpleNamespace(view_rotation=Quaternion((1,0,0,0)));session.timer=None;session.closed=False;session.command=None
        for name in ['step','modal','cleanup','header']:setattr(session,name,MethodType(getattr(pinmotion.CT_OT_pin_hold,name),session))
        actions.SESSIONS.add(session);return session
    def event(self,kind='MOUSEMOVE',value='NOTHING',x=100,y=100):
        return SimpleNamespace(type=kind,value=value,mouse_region_x=x,mouse_region_y=y,mouse_x=x,shift=False)
    def test_01_move_commits_on_g_release(self):
        session=self.session('G');before=connectors.world_matrix(self.pin.preview).translation.copy()
        self.assertEqual(session.modal(bpy.context,self.event(x=120,y=110)),{'RUNNING_MODAL'})
        center=connectors.world_matrix(self.pin.preview).translation
        self.assertLess((center-before-Vector((2,1,0))).length,1e-4)
        self.assertEqual(session.modal(bpy.context,self.event('G','RELEASE')),{'FINISHED'})
        self.assertNotIn(session,actions.SESSIONS)
        self.assertLess((connectors.world_matrix(self.pin.preview).translation-center).length,1e-6)
    def test_02_escape_restores_entire_transform(self):
        session=self.session('G');saved=self.pin.preview.matrix_basis.copy()
        session.modal(bpy.context,self.event(x=125,y=110))
        self.assertEqual(session.modal(bpy.context,self.event('ESC','PRESS')),{'CANCELLED'})
        self.assertLess(max(abs(saved[i][j]-self.pin.preview.matrix_basis[i][j]) for i in range(4) for j in range(4)),1e-6)
    def test_03_rotation_xyz_keeps_center_and_scale(self):
        self.pin.preview.scale=(1.1,.9,1.05);bpy.context.view_layer.update()
        for axis in 'XYZ':
            session=self.session('R',(130,100));before=connectors.world_matrix(self.pin.preview)
            session.modal(bpy.context,self.event(axis,'PRESS'))
            session.modal(bpy.context,self.event(x=100,y=130))
            after=connectors.world_matrix(self.pin.preview)
            self.assertLess((before.translation-after.translation).length,1e-6)
            for i in range(3):self.assertAlmostEqual(before.to_3x3().col[i].length,after.to_3x3().col[i].length,places=5)
            self.assertGreater(sum(abs(before[i][j]-after[i][j]) for i in range(3) for j in range(3)),.1)
            self.assertEqual(session.modal(bpy.context,self.event('R','RELEASE')),{'FINISHED'})
    def test_04_focus_loss_cancels_hold(self):
        session=self.session('G');session.modal(bpy.context,self.event(x=120,y=110))
        self.assertEqual(session.modal(bpy.context,self.event('WINDOW_DEACTIVATE')),{'CANCELLED'})
        self.assertNotIn(session,actions.SESSIONS)
    def test_05_center_preserves_rotation_scale_and_mesh(self):
        self.pin.preview.rotation_euler.rotate_axis('X',.15);self.pin.preview.scale=(1.1,.9,1.05)
        pinmotion.translate(self.pin,Vector((2,1,.3)));before=connectors.world_matrix(self.pin.preview).copy()
        shape=connectors.fingerprint(self.pin.preview.data)
        bpy.ops.contour.pin_action(action='CENTER');after=connectors.world_matrix(self.pin.preview)
        self.assertLess(after.translation.length,1e-3)
        self.assertLess(max(abs(before[i][j]-after[i][j]) for i in range(3) for j in range(3)),1e-5)
        self.assertEqual(shape,connectors.fingerprint(self.pin.preview.data))
    def test_06_two_spaced_pins_build_and_arrows_select(self):
        pinmotion.translate(self.pin,Vector((-3,0,0)))
        second=connectors.add_pin(bpy.context,self.s,self.item);pinmotion.translate(second,Vector((3,0,0)))
        self.assertEqual(len(self.item.pins),2)
        bpy.ops.contour.pin_action(action='PREV');self.assertEqual(bpy.context.active_object,self.pin.preview)
        bpy.ops.contour.pin_action(action='NEXT');self.assertEqual(bpy.context.active_object,second.preview)
        parts=workflow.build(bpy.context,self.s);self.assertEqual(len(parts),2)
        for obj in parts:self.assertEqual(geo.mesh_metrics(obj.data)['nonmanifold'],0)
    def test_07_surface_toggle_does_not_rebuild_deformation(self):
        obj=self.item.surface;obj['contour_deformed']=True;shape=connectors.fingerprint(obj.data)
        self.assertEqual(bpy.ops.contour.contact_surface(action='TOGGLE'),{'FINISHED'});self.assertTrue(obj.hide_get())
        self.assertEqual(bpy.ops.contour.contact_surface(action='TOGGLE'),{'FINISHED'});self.assertFalse(obj.hide_get())
        self.assertEqual(shape,connectors.fingerprint(obj.data));self.assertTrue(obj['contour_deformed'])
    def test_08_hotkeys_only_accept_selected_pins(self):
        context=SimpleNamespace(mode='OBJECT',area=Area(),region=SimpleNamespace(type='WINDOW'),scene=bpy.context.scene,active_object=bpy.context.active_object)
        self.assertFalse(pinmotion.CT_OT_pin_hold.poll(context))
        pinmotion.select_pin(bpy.context,self.item,self.pin);context.active_object=self.pin.preview
        self.assertTrue(pinmotion.CT_OT_pin_hold.poll(context))
        context.mode='EDIT_MESH';self.assertFalse(pinmotion.CT_OT_pin_hold.poll(context))
result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(PinMotion))
(ROOT/'test_results'/'pin_motion.json').write_text(json.dumps({'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors)}))
if not result.wasSuccessful():raise RuntimeError('Pin gesture checks failed')
