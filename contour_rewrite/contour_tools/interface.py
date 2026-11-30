# SPDX-License-Identifier: GPL-3.0-or-later
"""Four numbered stages, native Blender panels and contextual details."""
import bpy
from bpy.types import Panel,UIList
from .data import active_outline
from .workflow import results
from .metadata import NAME,VERSION_LABEL,DESCRIPTION,QUICK_START,COMMUNITY_LINKS


def properties(layout):
    layout.use_property_split=True;layout.use_property_decorate=False
    return layout


def message(layout,text,icon=None):
    import blf
    from .textflow import wrap
    context=bpy.context;scale=max(context.preferences.system.ui_scale,1.)
    region=context.region
    # UI labels use the theme's point size at Blender's effective DPI.
    points=context.preferences.ui_styles[0].widget.points
    width=(abs(region.view2d.region_to_view(region.width,0)[0]-region.view2d.region_to_view(0,0)[0])
           if region and region.type=='UI' else region.width if region else 300)
    pixels=max(80,width-64*scale)
    blf.size(0,points*context.preferences.system.dpi/72)
    for i,line in enumerate(wrap(text,pixels,lambda value:blf.dimensions(0,value)[0],20*scale if icon else 0)):
        if i==0 and icon:layout.label(text=line,icon=icon)
        else:layout.label(text=line)


def idle(context):
    from .actions import SESSIONS
    return not SESSIONS and context.mode=='OBJECT'


class CT_UL_outlines(UIList):
    def draw_item(self,context,layout,_data,item,_icon,_active_data,_active_propname,_index):
        row=layout.row(align=True);row.alert=bool(item.surface_error)
        row.prop(item,'enabled',text='')
        icon={'PLANE':'MESH_PLANE','CURVE':'CURVE_BEZCURVE','SURFACE':'CURVE_PATH','GROOVE':'MOD_SOLIDIFY'}[item.kind]
        row.prop(item,'name',text='',emboss=False,icon=icon)
        if item.helper:
            row.operator('contour.toggle_outline',text='',emboss=False,
                         icon='HIDE_ON' if item.helper.hide_get() else 'HIDE_OFF').uid=item.uid


class CT_PT_brand(Panel):
    bl_idname='CT_PT_brand'
    bl_label=NAME
    bl_space_type,bl_region_type,bl_category='VIEW_3D','UI',NAME
    bl_options={'HIDE_HEADER'};bl_order=0

    def draw(self,context):
        row=self.layout.row();row.scale_y=1.3
        row.label(text=NAME)
        right=row.row();right.alignment='RIGHT';right.label(text=VERSION_LABEL)
        header,body=self.layout.panel('contour_description',default_closed=True)
        header.label(text='Описание программы')
        if body is not None:
            message(body,DESCRIPTION)
            body.separator(factor=.4)
            for step in QUICK_START:message(body,step)
            body.label(text='Esc — отменить рисование')


class CT_PT_main(Panel):
    bl_idname='CT_PT_main'
    bl_label='1. Модель';bl_order=1
    bl_space_type,bl_region_type,bl_category='VIEW_3D','UI',NAME

    def draw(self,context):
        layout=self.layout;settings=context.scene.contour_settings
        from .progress import visible
        operation=visible()
        if operation:
            title,percent,stage=operation
            layout.progress(factor=percent/100,type='BAR',text=f'{title} · {percent}%')
            layout.label(text=stage)
            return
        from .actions import SESSIONS
        if SESSIONS:
            session=next(iter(SESSIONS))
            box=layout.box()
            if getattr(session,'pin_edit',False):
                box.label(text='Двигаем шип' if session.key=='G' else 'Вращаем шип')
                message(box,f'Держите {session.key} и двигайте мышь')
                message(box,f'Отпустите {session.key} — применить')
                box.label(text='X / Y / Z — ось · Esc — отмена')
                layout.operator('contour.capture_command',text='Отменить',icon='CANCEL').command='CANCEL'
                return
            elif getattr(session,'pocket_depth_edit',False):
                box.label(text='Глубина паза',icon='MOD_SOLIDIFY')
                message(box,'Двигайте мышь вдоль жёлтой нормали. Shift — точно.')
                box.label(text=f'Глубина: {session.item.depth_mm:.2f} мм')
                if session.item.surface_error:
                    warning=box.column();warning.alert=True;message(warning,session.item.surface_error)
                layout.operator('contour.capture_command',text='Готово',icon='CHECKMARK').command='FINISH'
                layout.operator('contour.capture_command',text='Отменить',icon='CANCEL').command='CANCEL'
            elif getattr(session,'pocket_picking',False):
                box.label(text='Выбор области паза',icon='RESTRICT_SELECT_OFF')
                message(box,'Щёлкните по части модели, которая станет вставкой')
                layout.operator('contour.capture_command',text='Отменить выбор',icon='CANCEL').command='CANCEL'
            elif getattr(session,'surface_edit',False):
                box.label(text='Мягкая деформация',icon='SCULPTMODE_HLT')
                message(box,'ЛКМ: изгиб · Shift: сгладить')
                message(box,'Колесо: размер кисти · Ctrl+Z: назад')
                layout.operator('contour.capture_command',text='Готово',icon='CHECKMARK').command='FINISH'
                layout.operator('contour.capture_command',text='Отменить',icon='CANCEL').command='CANCEL'
            else:
                projected=getattr(session,'projected',False)
                if projected:
                    box.label(text='Рисование · '+('Кривая' if session.mode=='CURVE' else 'Плоскость'),icon='GREASEPENCIL')
                    if session.method=='POLYLINE':message(box,'ЛКМ: точки · Ctrl + ЛКМ: двигать узел')
                    else:message(box,'Зажмите ЛКМ, проведите штрих и отпустите')
                else:
                    box.label(text=('Правка' if getattr(session,'editing',False) else 'Рисование')+f' · контур {len(session.completed)+1}/{session.total}',icon='GREASEPENCIL')
                    modes=box.row(align=True)
                    for kind,label in (('SURFACE','Обводка'),('GROOVE','Паз')):
                        modes.operator('contour.capture_command',text=label,depress=session.mode==kind).command='SET_'+kind
                    message(box,'Ctrl + ЛКМ: двигать поставленную точку')
                layout.operator('contour.capture_command',text='Готово · закончить штрих' if projected else 'Готово · замкнуть контур',icon='CHECKMARK').command='FINISH'
                layout.operator('contour.capture_command',text='Отменить',icon='CANCEL').command='CANCEL'
                live=getattr(session,'live',None)
                if getattr(session,'click_warning',''):message(layout,session.click_warning,icon='INFO')
                if live and live.loops:
                    if getattr(session,'finish_requested',False):message(layout,'Проверяю стык перед завершением…',icon='TIME')
                    if live.pending:
                        percent,stage=live.progress
                        layout.progress(factor=percent/100,type='BAR',text=f'{stage} · {percent}%')
                    if live.error:
                        warning=layout.box();warning.alert=True
                        connected=getattr(live,'reason','')=='CONNECTED'
                        message(warning,'Путь соединения — красным' if connected else 'Проблемные места — красным',icon='ERROR')
                        message(warning,live.error)
                        if connected and getattr(session,'mode','')=='SURFACE':
                            message(layout,'Обведите оставшееся соединение. Первая обводка сохранится.')
                            row=layout.row();row.enabled=not live.pending and len(session.points)>=3
                            row.operator('contour.capture_command',text='Добавить ещё обводку',icon='ADD').command='ADD_CONTACT'
                    else:message(layout,live.message,icon='CHECKMARK' if live.checked else 'INFO')
            layout.label(text='Enter: готово · Esc: отмена')
            return
        if context.mode!='OBJECT':
            layout.operator('contour.finish_edit',text='Готово · выйти из редактирования',icon='CHECKMARK')
            return
        row=layout.row(align=True)
        row.prop(settings,'source',text='')
        row.operator('contour.use_active',text='',icon='EYEDROPPER')
        if not settings.source:message(layout,'Выберите модель пипеткой',icon='INFO')


class Stage:
    bl_space_type,bl_region_type,bl_category='VIEW_3D','UI',NAME
    @classmethod
    def poll(cls,context):return idle(context) and context.scene.contour_settings.source is not None


class CT_PT_contours(Stage,Panel):
    bl_idname='CT_PT_contours';bl_label='2. Контуры';bl_order=2

    def draw(self,context):
        s=context.scene.contour_settings;layout=self.layout
        for pair in ((('PLANE','Плоскость','MESH_PLANE'),('CURVE','Кривая','CURVE_BEZCURVE')),
                     (('SURFACE','Обводка','GREASEPENCIL'),('GROOVE','Паз','MOD_SOLIDIFY'))):
            row=layout.row(align=True)
            for mode,label,icon in pair:
                row.operator('contour.choose_tool',text=label,icon=icon,depress=s.mode==mode).tool=mode
        layout.row(align=True).prop(s,'cut_mode',expand=True)
        col=properties(layout.column(align=True))
        if s.mode in {'SURFACE','GROOVE'}:
            col.prop(s,'contour_count',text='За раз')
            col.prop(s,'input_method',text='Рисовать')
        elif s.mode=='CURVE':col.prop(s,'curve_input',text='Рисовать')
        label='Нарисовать плоскость' if s.mode=='PLANE' else 'Нарисовать кривую' if s.mode=='CURVE' else 'Нарисовать контуры'
        row=layout.row();row.scale_y=1.2
        row.operator('contour.draw_outline',text=label,icon='GREASEPENCIL')
        if s.mode in {'PLANE','CURVE'}:message(layout,'Штрих только через нужную часть; концы — в пустом месте.')
        if s.outlines:
            layout.separator(factor=.4)
            layout.template_list('CT_UL_outlines','',s,'outlines',s,'active',rows=3)
            row=layout.row(align=True)
            row.operator('contour.edit_outline',text='Редактировать',icon='EDITMODE_HLT')
            row.operator('contour.remove_outline',text='',icon='REMOVE')
            item=active_outline(s)
            if item and item.kind in {'SURFACE','GROOVE'}:
                layout.operator('contour.convert_outline',
                                text='Преобразовать в обводку' if item.kind=='GROOVE' else 'Преобразовать в паз',
                                icon='ARROW_LEFTRIGHT')
            if item and item.surface_error:
                box=layout.box();box.alert=True
                box.label(text='Требует правки',icon='ERROR')
                message(box,item.surface_error)
                message(box,'Красным показано место, которое требует правки.')
                if item.kind=='SURFACE':
                    message(box,'«Построить результат» повторит проверку сохранённой обводки.')
                else:
                    message(box,'Контур сохранён. Измените точки или отключите его галочкой.')
        else:
            message(layout,'Проведите штрих через модель' if s.mode in {'PLANE','CURVE'} else 'ЛКМ: точки · Enter: замкнуть',icon='INFO')


def draw_pin(layout,s,item):
    if item and item.kind!='GROOVE' and item.pins:
        pin=item.pins[min(item.active_pin,len(item.pins)-1)]
        header,body=layout.panel('contour_pin',default_closed=False)
        header.prop(pin,'enabled',text='Шип на разрезе')
        if body is None or not pin.enabled:return
        body.enabled=pin.enabled and not item.surface_error
        row=body.row(align=True)
        arrows=row.row(align=True);arrows.enabled=len(item.pins)>1
        arrows.operator('contour.pin_action',text='',icon='TRIA_LEFT').action='PREV'
        row.label(text=f'Шип {item.active_pin+1} из {len(item.pins)}')
        arrows=row.row(align=True);arrows.enabled=len(item.pins)>1
        arrows.operator('contour.pin_action',text='',icon='TRIA_RIGHT').action='NEXT'
        row=body.row(align=True)
        row.operator('contour.pin_action',text='Добавить шип',icon='ADD').action='ADD'
        row.operator('contour.pin_action',text='',icon='REMOVE').action='REMOVE'
        col=properties(body.column(align=True));col.prop(pin,'shape')
        row=body.row(align=True)
        row.prop(pin,'size_preset',text='')
        row.operator('contour.pin_action',text='Подобрать',icon='PIVOT_MEDIAN').action='FIT'
        col=properties(body.column(align=True))
        col.prop(pin,'width_mm',text='Ширина, мм');col.prop(pin,'length_mm',text='Длина, мм')
        col.row(align=True).prop(pin,'side',expand=True)
        col.prop(pin,'clearance_mm',text='Зазор, мм')
        col.prop(pin,'end_clearance_mm',text='В глубину, мм')
        row=body.split(factor=.64,align=True)
        row.prop(pin,'attach_to_surface',text='Держать на стыке')
        row.operator('contour.pin_action',text='В центр',icon='PIVOT_MEDIAN').action='CENTER'
        body.operator('contour.pin_action',text='Выбрать шип в 3D',icon='RESTRICT_SELECT_OFF').action='SELECT'
        help=body.column(align=True)
        help.label(text='Курсор в 3D-виде:')
        help.label(text='Держите G — перемещение')
        help.label(text='Держите R — вращение')
        help.label(text='Отпустите клавишу — применить')
        help.label(text='X/Y/Z — ось; Esc — отмена')
    else:
        header,body=layout.panel('contour_pin_defaults',default_closed=True)
        header.prop(s,'connector_enabled',text='Шипы для новых разрезов')
        if body is None:return
        body.enabled=s.connector_enabled and not (item and item.surface_error)
        col=properties(body.column(align=True));col.prop(s,'connector_shape')
        col.prop(s,'connector_auto_size')
        if s.connector_auto_size:col.prop(s,'connector_size_preset')
        else:col.prop(s,'connector_width_mm');col.prop(s,'connector_length_mm')
        col.prop(s,'connector_clearance_mm')
        if item and item.kind!='GROOVE':body.operator('contour.pin_action',text='Добавить шип',icon='ADD').action='ADD'


class CT_PT_setup(Stage,Panel):
    bl_idname='CT_PT_setup';bl_label='3. Настройка реза';bl_order=3

    def draw(self,context):
        layout=self.layout;s=context.scene.contour_settings;item=active_outline(s)
        kind=item.kind if item else s.mode
        if item:layout.label(text=item.name,icon='EDITMODE_HLT')
        if kind=='SURFACE':
            parameters=item or s
            if not item:
                message(layout,'Нарисуйте или выберите контур',icon='INFO')
            else:
                header,body=layout.panel('contour_surface',default_closed=False)
                header.label(text='Поверхность стыка')
                if body is not None:
                    row=body.row(align=True)
                    visible=item.surface and not item.surface.hide_get()
                    row.operator('contour.contact_surface',text='Скрыть стык' if visible else 'Показать стык',icon='HIDE_ON' if visible else 'HIDE_OFF').action='TOGGLE'
                    row.operator('contour.contact_surface',text='Сгладить').action='SMOOTH'
                    row=body.row(align=True)
                    row.operator('contour.contact_surface',text='Мягкая кисть',icon='SCULPTMODE_HLT').action='BRUSH'
                    row.operator('contour.contact_surface',text='',icon='LOOP_BACK').action='RESET'
        elif kind=='GROOVE':
            parameters=item or s;col=properties(layout.column(align=True))
            col.prop(parameters,'depth_mm',text='Глубина, мм');col.prop(parameters,'clearance_mm',text='Зазор, мм')
            if item:
                row=layout.row(align=True)
                row.operator('contour.pocket_bottom',text='Двигать дно',icon='ORIENTATION_NORMAL').action='MOVE'
                visible=item.surface and item.show_pocket_bottom
                row.operator('contour.pocket_bottom',text='',icon='HIDE_OFF' if visible else 'HIDE_ON').action='TOGGLE'
                message(layout,'Дно повторяет модель. Потяните жёлтую стрелку для изменения глубины.')
                row=layout.row(align=True)
                row.operator('contour.pick_pocket_region',text='Выбрать область',icon='RESTRICT_SELECT_OFF')
                row.operator('contour.pick_pocket_region',text='Авто').clear=True
                message(layout,'Область выбрана щелчком' if item.pocket_seed_set else 'Область: меньшая по контуру',icon='CHECKMARK' if item.pocket_seed_set else 'INFO')
            header,body=layout.panel('contour_pocket_details',default_closed=True)
            header.label(text='Дно и остаток стенки')
            if body is not None:
                col=properties(body.column());col.prop(parameters,'bottom_gap_mm');col.prop(parameters,'floor_mm')
        elif kind=='PLANE':
            from .data import effective_cut_mode,new_cut_mode
            col=properties(layout.column());col.enabled=(effective_cut_mode(item) if item else new_cut_mode(s))=='LINE'
            col.prop(s,'gap_mm',text='Зазор реза, мм')
        elif kind=='CURVE' and item:properties(layout.column()).prop(item,'curve_tolerance_mm')
        if kind!='GROOVE':draw_pin(layout,s,item)


class CT_PT_result(Panel):
    bl_idname='CT_PT_result';bl_label='4. Результат';bl_order=4
    bl_space_type,bl_region_type,bl_category='VIEW_3D','UI',NAME

    @classmethod
    def poll(cls,context):return idle(context)

    def draw(self,context):
        layout=self.layout;s=context.scene.contour_settings
        enabled=[i for i in s.outlines if i.enabled];errors=sum(bool(i.surface_error) for i in enabled)
        row=layout.row();row.scale_y=1.35
        row.operator('contour.build',text='Создать пазы' if enabled and all(i.kind=='GROOVE' for i in enabled) else 'Построить результат',icon='MOD_BOOLEAN')
        if errors:
            row=layout.row();row.alert=True;row.label(text=f'Требуют правки: {errors}',icon='ERROR')
        elif enabled:layout.label(text=f'Включено контуров: {len(enabled)}',icon='CHECKMARK')
        bodies=results(s)
        if bodies:
            layout.label(text=f'Готово деталей: {len(bodies)}',icon='OUTLINER_OB_MESH')
            row=layout.row(align=True)
            row.operator('contour.show_source',text='Исходник',icon='HIDE_OFF')
            if any(o.get('contour_is_insert') for o in bodies):
                visible=any(o.get('contour_is_insert') and not o.hide_get() for o in bodies)
                row.operator('contour.toggle_inserts',text='Скрыть вставки' if visible else 'Показать вставки',icon='HIDE_ON' if visible else 'HIDE_OFF')
                message(layout,'Вставка остаётся в пазу. Скройте её, чтобы увидеть углубление.')
            if context.active_object in bodies:
                layout.operator('contour.use_active',text='Резать выбранную деталь',icon='MESH_DATA')
        layout.separator(factor=.6)
        layout.operator('contour.choose_export_collection',text='Экспорт коллекции…',icon='EXPORT')
        message(layout,'Все Mesh-объекты выбранной коллекции, включая вложенные.')



class CT_PT_contact(Panel):
    bl_idname='CT_PT_contact';bl_label='Связь с автором';bl_order=100
    bl_space_type,bl_region_type,bl_category='VIEW_3D','UI',NAME
    def draw(self,context):
        row=self.layout.row(align=True)
        from .community import icon_id
        for service,(label,_,_) in COMMUNITY_LINKS.items():
            row.operator('contour.community_link',text=label,icon_value=icon_id(service),emboss=False).service=service
        self.layout.label(text='Author: AurumWise')


CLASSES=(CT_UL_outlines,CT_PT_brand,CT_PT_main,CT_PT_contours,CT_PT_setup,CT_PT_result,CT_PT_contact)


def register():
    for cls in CLASSES:bpy.utils.register_class(cls)


def unregister():
    for cls in reversed(CLASSES):bpy.utils.unregister_class(cls)
