#!/usr/bin/env python3
"""Convert the SolidWorks STEP assembly of the robot into one light STL for Gazebo and RViz (M5.9).

Steps: read the STEP (all parts, placed as in the assembly), drop parts smaller than
--min-part mm (screws, resistors), mesh every face, move to the robot frame, simplify by
vertex clustering (--cell m), write a binary STL.

Robot frame (base_link): on the floor, midway between the tracks and midway along them;
x forward, y left, z up, metres. The SolidWorks file has X forward, Y up, Z to the right:
  x = (X - X0) / 1000,  y = -(Z - Z0) / 1000,  z = (Y - Y0) / 1000
Default origin for "final assembly.STEP" (2026-11-25), measured from the tracks:
  X0 = 740 (middle of the 596..884 belts), Y0 = 914 (belt bottom), Z0 = 1409 (between belts).

Needs the OpenCASCADE Python binding (not a system package; installed apart, D-015):
  python3 -m pip install --target ~/.venvs/cad/lib cadquery-ocp
  (then delete ~/.venvs/cad/lib/numpy* so the system NumPy is used)
Run:
  PYTHONPATH=~/.venvs/cad/lib python3 -s scripts/cad/step_to_stl.py \
      "$HOME/robot cad/final assembly.STEP" \
      src/gas_robot_bringup/models/gas_robot/meshes/gas_robot.stl

Mesh for Gazebo without the moving SO-101 links (M5.9 N, D-016): the simulated arm camera sits
where the arm's zero pose would hold it, and the arm in its CAD pose would stand in its view.
The arm base, turntable and shoulder servo stay; RViz keeps showing the full gas_robot.stl.
  PYTHONPATH=~/.venvs/cad/lib python3 -s scripts/cad/step_to_stl.py \
      "$HOME/robot cad/final assembly.STEP" \
      src/gas_robot_bringup/models/gas_robot/meshes/gas_robot_no_arm_links.stl \
      --skip 'SO101[^/]*/(Upper_arm|Under_arm|Motor_holder_SO101_Wrist|Wrist_Roll|Сборка14_[234]|gripper)'
"""
import argparse
import re
import struct

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def read_parts(path):
    """All leaf shapes of the STEP assembly, each moved to its place in the assembly.

    Returns (name path, shape) pairs; the name path joins the part names of the assembly tree
    with "/", e.g. "SO101 Assembl v3.stp/gripper.stp/dito1.stp".
    """
    doc = TDocStd_Document(TCollection_ExtendedString('doc'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != 1:
        raise SystemExit(f'cannot read {path}')
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    shapes = []

    def name(label):
        attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
        return '?'

    def walk(label, loc, path):
        if tool.IsReference_s(label):
            ref = TDF_Label()
            tool.GetReferredShape_s(label, ref)
            walk(ref, loc.Multiplied(tool.GetLocation_s(label)), path + [name(ref)])
        elif tool.IsAssembly_s(label):
            kids = TDF_LabelSequence()
            tool.GetComponents_s(label, kids, False)
            for i in range(1, kids.Length() + 1):
                walk(kids.Value(i), loc, path)
        else:
            shapes.append(('/'.join(path), tool.GetShape_s(label).Moved(loc)))

    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), [])
    return shapes


def triangles(shapes, deflection_mm, min_part_mm):
    """Triangles (n, 3, 3) in mm, SolidWorks axes."""
    out = []
    for shape in shapes:
        box = Bnd_Box()
        BRepBndLib.Add_s(shape, box)
        if box.IsVoid():
            continue
        x0, y0, z0, x1, y1, z1 = box.Get()
        if max(x1 - x0, y1 - y0, z1 - z0) < min_part_mm:
            continue
        BRepMesh_IncrementalMesh(shape, deflection_mm, False, 0.5, True)
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        while explorer.More():
            face = TopoDS.Face_s(explorer.Current())
            explorer.Next()
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is None:
                continue
            trsf = loc.Transformation()
            pts = np.array([[p.X(), p.Y(), p.Z()] for p in
                            (tri.Node(i).Transformed(trsf) for i in range(1, tri.NbNodes() + 1))])
            idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
            if face.Orientation() == TopAbs_REVERSED:
                idx = idx[:, [0, 2, 1]]
            out.append(pts[idx])
    return np.concatenate(out)


def simplify(tris, cell):
    """Vertex clustering: snap vertices to a grid, drop collapsed and duplicate triangles."""
    verts = tris.reshape(-1, 3)
    _, inv = np.unique(np.floor(verts / cell).astype(np.int64), axis=0, return_inverse=True)
    inv = inv.ravel()
    count = np.bincount(inv)
    rep = np.stack([np.bincount(inv, verts[:, d]) / count for d in range(3)], axis=1)
    faces = inv.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2])
                  & (faces[:, 0] != faces[:, 2])]
    _, keep = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return rep[faces[np.sort(keep)]]


def cut_lidar_window(tris, centre, z_band, radius):
    """Remove the triangles of the LiDAR housing that cross its scan plane (its optical window).

    The Gazebo GPU LiDAR renders the visual mesh; sitting inside the C1 housing it would see the
    housing wall 28 mm away in every direction. On the real C1 the laser leaves through a window.
    """
    cxy = np.asarray(centre[:2])
    near = np.linalg.norm(tris[:, :, :2].mean(axis=1) - cxy, axis=1) < radius
    crosses = (tris[:, :, 2].min(axis=1) <= z_band[1]) & (tris[:, :, 2].max(axis=1) >= z_band[0])
    return tris[~(near & crosses)]


def write_stl(path, tris):
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'], rec['v'] = normals, tris
    with open(path, 'wb') as f:
        f.write(b'gas_robot'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('step')
    ap.add_argument('stl')
    ap.add_argument('--origin', type=float, nargs=3, default=[740.0, 914.0, 1409.0],
                    metavar=('X0', 'Y0', 'Z0'), help='base_link in SolidWorks coordinates [mm]')
    ap.add_argument('--deflection', type=float, default=1.0, help='meshing tolerance [mm]')
    ap.add_argument('--min-part', type=float, default=6.0, help='drop smaller parts [mm]')
    ap.add_argument('--cell', type=float, default=0.003, help='simplification grid [m]')
    ap.add_argument('--lidar', type=float, nargs=3, default=[0.226, 0.001, 0.116],
                    metavar=('X', 'Y', 'Z'), help='LiDAR scan centre in base_link [m]')
    ap.add_argument('--window', type=float, nargs=2, default=[0.0, 0.0],
                    metavar=('HALF_HEIGHT', 'RADIUS'),
                    help='optical window cut around the scan plane [m] for a GPU LiDAR (gpu_ray did not work in VMware, 2026-11-26), e.g. 0.008 0.04; default 0 0 = no cut')
    ap.add_argument('--skip', default='',
                    help='regular expression: leave out every part whose name path matches it '
                         '(e.g. the moving SO-101 links, see the M5.9 N example at the top)')
    a = ap.parse_args()

    parts = read_parts(a.step)
    if a.skip:
        skipped = [n for n, _ in parts if re.search(a.skip, n)]
        print(f'--skip: {len(skipped)} of {len(parts)} parts left out')
        parts = [(n, s) for n, s in parts if not re.search(a.skip, n)]
    shapes = [s for _, s in parts]
    t = triangles(shapes, a.deflection, a.min_part)
    x0, y0, z0 = a.origin
    robot = np.empty_like(t)
    robot[..., 0] = (t[..., 0] - x0) / 1000.0
    robot[..., 1] = -(t[..., 2] - z0) / 1000.0
    robot[..., 2] = (t[..., 1] - y0) / 1000.0
    small = simplify(robot, a.cell)
    if a.window[0] > 0:
        before = len(small)
        z = a.lidar[2]
        small = cut_lidar_window(small, a.lidar, (z - a.window[0], z + a.window[0]), a.window[1])
        print(f'LiDAR window: {before - len(small)} triangles removed')
    write_stl(a.stl, small)
    v = small.reshape(-1, 3)
    print(f'{len(shapes)} parts, {len(t)} -> {len(small)} triangles')
    print('x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f m' % (
        v[:, 0].min(), v[:, 0].max(), v[:, 1].min(), v[:, 1].max(), v[:, 2].min(), v[:, 2].max()))


if __name__ == '__main__':
    main()
