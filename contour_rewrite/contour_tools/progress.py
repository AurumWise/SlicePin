# SPDX-License-Identifier: GPL-3.0-or-later
"""Stage-based progress shared by the worker and foreground operators."""
from contextlib import contextmanager
from contextvars import ContextVar

_reporter = ContextVar('slicepin_reporter', default=None)
_visible = None


@contextmanager
def use(reporter):
    token = _reporter.set(reporter)
    try:
        yield
    finally:
        _reporter.reset(token)


def report(percent, label):
    reporter = _reporter.get()
    if reporter:
        reporter(percent, label)


@contextmanager
def span(start, end):
    parent = _reporter.get()
    if parent is None:
        yield
        return
    with use(lambda percent, label: parent(start + (end - start) * percent / 100, label)):
        yield


def visible():
    return _visible


def reporting():
    return _reporter.get() is not None


@contextmanager
def display(context, title):
    import bpy
    from time import monotonic

    global _visible
    wm = context.window_manager
    window = context.window
    previous = _visible
    last_draw = 0.
    drawn_label = None

    def update(percent, label):
        nonlocal last_draw, drawn_label
        global _visible
        value = max(_visible[1], min(100, int(percent)))
        _visible = (title, value, label)
        if not window or bpy.app.background:
            return
        wm.progress_update(value)
        now = monotonic()
        if label == drawn_label and now - last_draw < .15 and value < 100:
            return
        last_draw = now
        drawn_label = label
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()
        try:
            bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=1)
        except RuntimeError:
            pass

    _visible = (title, 0, 'Подготовка')
    if window and not bpy.app.background:
        wm.progress_begin(0, 100)
    try:
        with use(update):
            update(0, 'Подготовка')
            yield
            update(100, 'Готово')
    finally:
        _visible = previous
        if window and not bpy.app.background:
            wm.progress_end()
            for area in window.screen.areas:
                if area.type == 'VIEW_3D':
                    area.tag_redraw()
