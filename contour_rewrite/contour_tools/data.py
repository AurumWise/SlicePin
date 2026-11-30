# SPDX-License-Identifier: GPL-3.0-or-later
"""Persistent scene settings. Coordinates are in source object space."""
import bpy
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty,
                       FloatProperty, FloatVectorProperty, IntProperty,
                       PointerProperty, StringProperty)
from bpy.types import PropertyGroup

PLAN_LOADING=False


def source_poll(_self, obj):
    return obj.type=='MESH' and (not obj.get('contour_owned') or obj.get('contour_role') in {'RESULT','SOURCE'})


def source_changed(self,context):
    if context and not PLAN_LOADING:
        from .plans import source_changed as switch_plan
        switch_plan(self,context)


def pin_changed(self, context):
    if PLAN_LOADING:return
    if self.preview and context:
        from .connectors import refresh_pin
        refresh_pin(self, context.scene)


def pin_dimensions_changed(self,context):
    if PLAN_LOADING:return
    from . import connectors
    if not connectors.FITTING:self.auto_size=False
    pin_changed(self,context)


def pin_attachment_changed(self,context):
    if PLAN_LOADING:return
    if context and self.attach_to_surface:
        from .connectors import attach_pin_centers
        for item in context.scene.contour_settings.outlines:
            if any(pin.uid==self.uid for pin in item.pins):attach_pin_centers(context,item);break


def cut_changed(self, context):
    if PLAN_LOADING:return
    if context:
        from .previews import refresh_item
        refresh_item(context, self)


def pocket_changed(self,context):
    if PLAN_LOADING or not context or self.kind!='GROOVE':return
    from .pocketpreview import changed
    changed(self,context)


def pocket_clearance_changed(self,context):
    if PLAN_LOADING or not context or self.kind!='GROOVE':return
    from .pocketpreview import changed
    changed(self,context,reroute=True)


def units_changed(self,context):
    if PLAN_LOADING:return
    if context:
        from .connectors import refresh_pin
        for item in self.outlines:
            for pin in item.pins:refresh_pin(pin,context.scene)
            if item.kind=='GROOVE':
                from .pocketpreview import changed
                changed(item,context,reroute=True)


CUT_MODES=[('LINE','По линии','Разрезать полигоны по нарисованному контуру, без ступенек по рёбрам'),
           ('POLYGONS','По полигонам','Провести границу по рёбрам уточнённой сетки')]


def surface_mode_changed(self,context):
    if PLAN_LOADING:return
    if not context:return
    if not self.helper:return
    try:
        if self.kind=='SURFACE':
            from . import caps
            caps.prepare(context,self,force=True)
        elif self.kind=='GROOVE':
            from .feedback import prepare_item
            prepare_item(context,self)
        elif self.kind in {'PLANE','CURVE'}:
            from .previews import refresh_item
            refresh_item(context,self)
        if self.kind!='GROOVE':self.surface_error=''
    except (ValueError,RuntimeError) as error:
        self.surface_error=str(error);context.scene.contour_settings.status=str(error)


def effective_cut_mode(item):
    # Camera cuts in older projects already used exact intersections.
    if item.kind in {'PLANE','CURVE'} and not item.is_property_set('surface_cut_mode'):return 'LINE'
    return item.surface_cut_mode


def new_cut_mode(settings,kind=None):
    if (kind or settings.mode) in {'PLANE','CURVE'} and not settings.is_property_set('surface_cut_mode'):return 'LINE'
    return settings.surface_cut_mode


def get_cut_mode(self):
    item=active_outline(self)
    value=effective_cut_mode(item) if item and item.kind==self.mode else new_cut_mode(self)
    return 0 if value=='LINE' else 1


def set_cut_mode(self,value):
    mode='LINE' if value==0 else 'POLYGONS'
    self.surface_cut_mode=mode
    item=active_outline(self)
    if item and item.kind==self.mode and effective_cut_mode(item)!=mode:item.surface_cut_mode=mode


def active_changed(self,context):
    if PLAN_LOADING:return
    item=active_outline(self)
    if item:self.mode=item.kind


class CT_Point(PropertyGroup):
    co: FloatVectorProperty(size=3, subtype='XYZ')


class CT_Pin(PropertyGroup):
    uid: StringProperty()
    unit_scale_hint: FloatProperty(default=0,min=0,options={'HIDDEN'})
    enabled: BoolProperty(name="Добавить шип", default=True, update=pin_changed)
    shape: EnumProperty(name="Форма", items=[('CYLINDER',"Цилиндр",""),('BOX',"Квадрат",""),
                                            ('HEX',"Шестигранник",""),
                                            ('CHAMFER_BOX',"Куб с фасками","Наружный торец на 10% уже основания; все рёбра с фасками")], update=pin_changed)
    width_mm: FloatProperty(name="Ширина, мм",default=5,min=.001,update=pin_dimensions_changed)
    length_mm: FloatProperty(name="Длина, мм",default=6,min=.001,update=pin_dimensions_changed)
    auto_size: BoolProperty(name='Подбирать по геометрии',default=False)
    attach_to_surface: BoolProperty(name='Держать на стыке',default=True,update=pin_attachment_changed,
                                   description='При перемещении удерживать центр шипа на будущем стыке. Отключите для свободного перемещения по глубине')
    size_preset: EnumProperty(name='Размер',items=[('SMALL','Малый',''),('MEDIUM','Средний',''),('LARGE','Большой','')],default='MEDIUM')
    clearance_mm: FloatProperty(name="Зазор на сторону, мм",default=.15,min=0)
    end_clearance_mm: FloatProperty(name="Зазор по глубине, мм",default=.15,min=0)
    side: EnumProperty(name="Сторона шипа",items=[('A',"A","Шип на стороне A"),
                                                  ('B',"B","Шип на стороне B")],update=pin_changed)
    preview: PointerProperty(type=bpy.types.Object)
    auto_place: BoolProperty(name="Привязать центр к разрезу",default=True,
                            description="Уточнить начальное положение по вычисленной границе; ручное G/R/S сохраняется")


class CT_Outline(PropertyGroup):
    uid: StringProperty()
    name: StringProperty(default="Обводка")
    enabled: BoolProperty(default=True, name="Использовать")
    kind: EnumProperty(items=[('SURFACE', "Обводка", "Разделить по поверхности"),
                              ('GROOVE', "Паз", "Замкнутый паз с дном"),
                              ('PLANE', "Плоскость", "Сквозное разделение"),
                              ('CURVE', "Кривая", "Открытый штрих, проекция сквозь модель")])
    source: PointerProperty(type=bpy.types.Object)
    helper: PointerProperty(type=bpy.types.Object)
    surface: PointerProperty(type=bpy.types.Object)
    pocket_marker: PointerProperty(type=bpy.types.Object)
    diagnostic: PointerProperty(type=bpy.types.Object)
    pocket_seed: FloatVectorProperty(size=3)
    pocket_seed_set: BoolProperty(default=False)
    show_pocket_bottom: BoolProperty(name='Показать дно',default=True)
    view_direction: FloatVectorProperty(size=3,default=(0,0,-1))
    view_right: FloatVectorProperty(size=3,default=(1,0,0))
    view_up: FloatVectorProperty(size=3,default=(0,1,0))
    camera_origin: FloatVectorProperty(size=3)
    perspective: BoolProperty(default=False)
    curve_tolerance_mm: FloatProperty(name='Точность кривой, мм',default=.02,min=.001,max=1,precision=3,update=cut_changed)
    batch_uid: StringProperty()
    pins: CollectionProperty(type=CT_Pin)
    pins_initialized: BoolProperty(default=False)
    active_pin: IntProperty(default=0,min=0)
    surface_smoothing: IntProperty(name='Сглаживание края',default=8,min=0,max=64)
    surface_cut_mode: EnumProperty(name='Граница реза',items=CUT_MODES,default='POLYGONS',update=surface_mode_changed)
    surface_error: StringProperty(default='')
    points: CollectionProperty(type=CT_Point)
    width_mm: FloatProperty(name="Ширина, мм", default=1.2, min=.01, max=1000)
    clearance_mm: FloatProperty(name="Зазор на сторону, мм", default=.15, min=0,update=pocket_clearance_changed)
    bottom_gap_mm: FloatProperty(name="Зазор под вставкой, мм", default=.15, min=0,update=pocket_changed)
    depth_mm: FloatProperty(name="Глубина, мм", default=2., min=.01, max=1000,update=pocket_changed)
    floor_mm: FloatProperty(name="Остаток стенки, мм", default=.4, min=.01, max=1000,update=pocket_changed)


class CT_Plan(PropertyGroup):
    source:PointerProperty(type=bpy.types.Object)
    owner_id:StringProperty()
    outlines:CollectionProperty(type=CT_Outline)
    active:IntProperty(default=-1)
    mode:StringProperty(default='PLANE')
    gap_mm:FloatProperty(default=0)
    size_basis:StringProperty(default='MODEL_MM')


class CT_Settings(PropertyGroup):
    source: PointerProperty(type=bpy.types.Object, poll=source_poll, name="Объект",update=source_changed)
    plan_source:PointerProperty(type=bpy.types.Object)
    saved_plans:CollectionProperty(type=CT_Plan)
    outlines: CollectionProperty(type=CT_Outline)
    active: IntProperty(default=0,update=active_changed)
    mode: EnumProperty(name="Режим", items=[
        ('SURFACE', "Обводка", "Замкнутый сквозной рез по поверхности"),
        ('GROOVE', "Паз", "Углубление и отдельная вставка по замкнутой обводке"),
        ('PLANE', "Плоскость", "Разделить по штриху"),
        ('CURVE', "Кривая", "Криволинейная проекция штриха")], default='PLANE')
    input_method: EnumProperty(name="Рисование", items=[
        ('FREEHAND', "От руки", "Зажать ЛКМ и обвести поверхность"),
        ('POLYLINE', "Точками", "ЛКМ добавляет точки; Enter замыкает")],default='POLYLINE')
    contour_count: IntProperty(name="Контуров за раз",default=1,min=1,max=32)
    surface_cut_mode: EnumProperty(name='Граница новых обводок',items=CUT_MODES,default='POLYGONS')
    cut_mode: EnumProperty(name='Способ реза',items=CUT_MODES,get=get_cut_mode,set=set_cut_mode)
    curve_input: EnumProperty(name="Кривая",items=[('STROKE',"Штрих","Провести мышью от края до края"),
                                                  ('POINTS',"Точки","Точки в проекции камеры; Enter завершает")])
    size_basis: EnumProperty(name="Размеры модели",items=[('MODEL_MM',"Автоматически","Учитывать единицы сцены; без единиц считать координаты миллиметрами"),
                                                         ('SCENE',"Единицы сцены","Учитывать Unit Scale Blender")],update=units_changed)
    connector_enabled: BoolProperty(name="Добавлять шипы",default=True)
    connector_auto_size: BoolProperty(name='Размер по геометрии',default=True)
    connector_size_preset: EnumProperty(name='Размер',items=[('SMALL','Малый',''),('MEDIUM','Средний',''),('LARGE','Большой','')],default='MEDIUM')
    connector_shape: EnumProperty(name="Форма",items=[('CYLINDER',"Цилиндр",""),('BOX',"Квадрат",""),('HEX',"Шестигранник",""),
                                                      ('CHAMFER_BOX',"Куб с фасками","Наружный торец на 10% уже основания; все рёбра с фасками")])
    connector_width_mm: FloatProperty(name="Ширина, мм",default=5,min=.05)
    connector_length_mm: FloatProperty(name="Длина, мм",default=6,min=.1)
    connector_clearance_mm: FloatProperty(name="Зазор на сторону, мм",default=.15,min=0)
    connector_side: EnumProperty(name="Шип на стороне",items=[('A',"A",""),('B',"B","")])
    width_mm: FloatProperty(name="Ширина, мм", default=1.2, min=.01)
    clearance_mm: FloatProperty(name="Зазор на сторону, мм", default=.15, min=0)
    bottom_gap_mm: FloatProperty(name="Зазор под вставкой, мм", default=.15, min=0)
    depth_mm: FloatProperty(name="Глубина, мм", default=2., min=.01)
    floor_mm: FloatProperty(name="Остаток стенки, мм", default=.4, min=.01)
    gap_mm: FloatProperty(name="Зазор плоскостей, мм", default=0, min=0,
                          description='Зазор между половинами плоскости в режиме «По линии»')
    status: StringProperty(default="Исходная модель сохраняется")
    owner_id: StringProperty()
    export_collection: PointerProperty(name='Коллекция',type=bpy.types.Collection)
    export_directory: StringProperty(name="Папка", subtype='DIR_PATH')
    export_format: EnumProperty(name="Формат", items=[('STL', "STL", ""), ('OBJ', "OBJ", "")])
    export_scale_factor: FloatProperty(name='Масштаб',default=1.,min=.000001,soft_min=.01,soft_max=10.,precision=4,
        description='Общий множитель размеров всех экспортируемых моделей: 1 — исходный размер, 0.5 — вдвое меньше, 2 — вдвое больше')


CLASSES = (CT_Point, CT_Pin, CT_Outline, CT_Plan, CT_Settings)


def active_outline(settings):
    return settings.outlines[settings.active] if 0 <= settings.active < len(settings.outlines) else None


def millimeters(scene, value):
    # Blender's internal length is a metre at unit scale 1, even with units NONE.
    settings = getattr(scene,'contour_settings',None)
    if settings and settings.size_basis == 'MODEL_MM' and scene.unit_settings.system=='NONE':
        return value
    return value / (1000 * max(scene.unit_settings.scale_length, 1e-12))


def export_scale(scene):
    settings=getattr(scene,'contour_settings',None)
    return (settings.export_scale_factor if settings else 1.) / millimeters(scene, 1.)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Scene.contour_settings = PointerProperty(type=CT_Settings)


def unregister():
    del bpy.types.Scene.contour_settings
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)

