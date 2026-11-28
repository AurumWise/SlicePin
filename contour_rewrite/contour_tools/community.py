# SPDX-License-Identifier: GPL-3.0-or-later
"""Bundled service icons and explicit user-initiated links to the author's pages."""
from pathlib import Path
import bpy
import bpy.utils.previews
from .metadata import COMMUNITY_LINKS

_previews=None


def icon_id(service):
    return _previews[service].icon_id if _previews and service in _previews else 0


def register():
    global _previews
    _previews=bpy.utils.previews.new()
    try:
        for service in COMMUNITY_LINKS:
            path=Path(__file__).parent/'icons'/(service.lower()+'.png')
            _previews.load(service,str(path),'IMAGE')
    except Exception:
        unregister();raise


def unregister():
    global _previews
    if _previews is not None:
        bpy.utils.previews.remove(_previews);_previews=None
