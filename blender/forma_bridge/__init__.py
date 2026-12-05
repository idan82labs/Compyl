# SPDX-License-Identifier: GPL-3.0-or-later
"""Forma bridge: the Python side that runs inside stock Blender (``blender -b`` or the
``bpy`` module).

It speaks a fixed JSON-lines command set (see ``worker.py``). There is deliberately no
command that executes or evaluates code supplied by a caller.
"""

__version__ = "0.1.0"
PROTOCOL = "forma.bridge/1"
WORKER_NAME = "forma-bridge " + __version__
