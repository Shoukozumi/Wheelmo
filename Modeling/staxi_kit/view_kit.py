"""Show the Staxi with the LiDAR mount in the OCP CAD Viewer panel in VS Code (rotate, zoom, hide parts).

    ~/.venvs/wheelchair/bin/python view_kit.py [--occupant] [--parked]   # from Modeling/staxi_kit/

Open the viewer first: VS Code -> OCP CAD Viewer sidebar -> Open viewer (or Ctrl+K V).
"""
import argparse
import sys
import tempfile
from pathlib import Path

import trimesh
from build123d import import_stl
from ocp_vscode import show
from ocp_vscode.comms import get_port

import build_kit
import kit
import kit_params as K


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--occupant", action="store_true", help="also show the 400 lb occupant (as a mesh)")
    ap.add_argument("--parked", action="store_true", help="brake bar released (default: squeezed, as when driving)")
    a = ap.parse_args()
    if get_port() is None:
        sys.exit("No OCP CAD Viewer is open. In VS Code: OCP CAD Viewer sidebar -> Open viewer (or Ctrl+K V), then re-run.")
    shapes, names, colors = [], [], []
    for name, shape, kind in build_kit.chair_parts(brake_squeezed=not a.parked):
        shapes.append(shape); names.append(f"staxi_{name}"); colors.append(build_kit.CHAIR_COLORS[kind])
    for name, shape, kind in kit.parts():
        shapes.append(shape); names.append(name); colors.append(kit.COLORS[kind])
    if a.occupant:
        occ = trimesh.load(K.OCCUPANT_STL)  # metres -> mm, then a shape the viewer can show
        occ.apply_scale(1000.0)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "occupant_mm.stl"
            occ.export(path)
            shapes.append(import_stl(str(path)))
        names.append("occupant"); colors.append("#cfc8bc")
    show(*shapes, names=names, colors=colors)


if __name__ == "__main__":
    main()
