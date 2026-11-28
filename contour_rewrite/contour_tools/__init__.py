# SPDX-License-Identifier: GPL-3.0-or-later
"""Контур: a new implementation using the public Blender Python API."""

from .metadata import NAME,VERSION,AUTHOR

bl_info = {
    "name": NAME, "author": AUTHOR,
    "version": VERSION, "blender": (4, 2, 0),
    "location": "3D View > Sidebar > "+NAME, "category": "Mesh",
    "description": "Замкнутые обводки, локальные пазы и разделение модели",
}

from . import data, actions, interface, previews,community,feedback


def register():
    data.register()
    actions.register()
    community.register()
    interface.register()
    previews.register()
    feedback.register()


def unregister():
    actions.cancel_sessions()
    feedback.unregister()
    previews.unregister()
    interface.unregister()
    community.unregister()
    actions.unregister()
    data.unregister()

