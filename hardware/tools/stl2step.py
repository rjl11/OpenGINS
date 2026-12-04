#!/usr/bin/env python3
"""Convert an OpenSCAD STL to a STEP solid, for CAD programs that want STEP.

OpenSCAD 2021.01 has no STEP export, so the STL's triangles are sewn into a
closed shell, made a solid, and coplanar triangles are merged into single
faces (flat faces come out clean; round ones stay faceted, as in the STL).
The result is a solid for measuring and fitting parts against, not a
parametric model: edit the .scad, not the STEP.

    python stl2step.py in.stl out.step

Needs OCP (pip install cadquery-ocp). Exits 1 if the result isn't one valid
closed solid.
"""
import sys

from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.StlAPI import StlAPI_Reader
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Shape


to_shell = getattr(TopoDS, "Shell_s", None) or TopoDS.Shell   # renamed in newer OCP


def count(shape, kind):
    n, e = 0, TopExp_Explorer(shape, kind)
    while e.More():
        n += 1
        e.Next()
    return n


def faces(shape):
    out, e = [], TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        out.append(e.Current())
        e.Next()
    return out


def merge_faces(solid, name):
    """Merge coplanar triangles (OCCT's UnifySameDomain). A merged face with
    many holes, such as the base's floor, can come out invalid; then the
    triangles that went into it are kept as they are and the rest merged."""
    tris = faces(solid)
    keep = []
    for _ in range(4):
        unify = ShapeUpgrade_UnifySameDomain(solid, True, True, True)
        for k in keep:
            unify.KeepShape(k)
        unify.Build()
        bad = [f for f in faces(unify.Shape()) if not BRepCheck_Analyzer(f).IsValid()]
        if not bad and BRepCheck_Analyzer(unify.Shape()).IsValid():
            return unify.Shape()
        hist = unify.History()
        for t in tris:
            if any(m.IsSame(b) for m in hist.Modified(t) for b in bad):
                e = TopExp_Explorer(t, TopAbs_EDGE)
                while e.More():
                    keep.append(e.Current())
                    e.Next()
    print(f"{name}: merged faces not valid, keeping the triangles")
    return solid


def main(src, dst):
    mesh = TopoDS_Shape()
    if not StlAPI_Reader().Read(mesh, src):
        sys.exit(f"{src}: can't read")
    sew = BRepBuilderAPI_Sewing(1e-4)
    sew.Add(mesh)
    sew.Perform()
    sewn = sew.SewedShape()

    # One solid from all the closed shells (several when a part has a cavity
    # or separate bodies; OpenSCAD writes outward-facing triangles).
    mk = BRepBuilderAPI_MakeSolid()
    e = TopExp_Explorer(sewn, TopAbs_SHELL)
    while e.More():
        mk.Add(to_shell(e.Current()))
        e.Next()
    solid = mk.Solid()

    solid = merge_faces(solid, dst)

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, props)
    vol = props.Mass()
    ok = BRepCheck_Analyzer(solid).IsValid() and vol > 0
    print(f"{dst}: {count(mesh, TopAbs_FACE)} triangles -> {count(solid, TopAbs_FACE)} faces, "
          f"{vol / 1000:.1f} cm3, {'valid solid' if ok else 'NOT a valid solid'}")
    if not ok:
        sys.exit(1)

    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
    w = STEPControl_Writer()
    w.Transfer(solid, STEPControl_AsIs)
    if w.Write(dst) != IFSelect_RetDone:
        sys.exit(f"{dst}: can't write")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
