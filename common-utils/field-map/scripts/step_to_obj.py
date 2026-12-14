"""One-off prep: STEP field assembly -> OBJ with one `o` group per part, named by assembly path.

Only needed when the field CAD comes as STEP (the official VEX field CAD does). A Fusion STL/OBJ
export can go straight to field_map_tool. Needs OpenCASCADE bindings:
    conda create -n fieldcad -c conda-forge python=3.11 ocp

    python step_to_obj.py field.STEP --list parts.csv          # every leaf part with its bbox (in)
    python step_to_obj.py field.STEP --out field.obj --include "*Loader*" "*Goal*" ...

Coordinates are written in mm, the STEP's native frame; field_sources_*.yaml does the rest.
"""

import argparse
import fnmatch
import sys

from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

MM_PER_IN = 25.4


def label_name(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return "?"


def leaves(shape_tool, label, loc, path):
    """Yields (path, located shape) for every leaf part under label."""
    if shape_tool.IsReference_s(label):
        ref = TDF_Label()
        shape_tool.GetReferredShape_s(label, ref)
        loc = loc.Multiplied(shape_tool.GetLocation_s(label))
        label = ref
    name = path + "/" + label_name(label) if path else label_name(label)

    if shape_tool.IsAssembly_s(label):
        children = TDF_LabelSequence()
        shape_tool.GetComponents_s(label, children, False)
        for i in range(1, children.Length() + 1):
            yield from leaves(shape_tool, children.Value(i), loc, name)
    else:
        shape = shape_tool.GetShape_s(label)
        if not shape.IsNull():
            yield name, shape.Moved(loc)


def read_step(path):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        sys.exit(f"cannot read {path}")
    reader.Transfer(doc)
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        yield from leaves(shape_tool, roots.Value(i), TopLoc_Location(), "")


def write_list(parts, out_path):
    with open(out_path, "w", encoding="utf-8") as out:
        out.write("path,xmin_in,ymin_in,zmin_in,xmax_in,ymax_in,zmax_in\n")
        for name, shape in parts:
            box = Bnd_Box()
            BRepBndLib.Add_s(shape, box)
            if box.IsVoid():
                continue
            b = [v / MM_PER_IN for v in box.Get()]
            out.write('"{}",{}\n'.format(name.replace('"', "'"), ",".join(f"{v:.2f}" for v in b)))


def write_obj(parts, out_path, patterns, deflection_mm):
    written = 0
    offset = 0  # OCC triangle indices are already 1-based, like OBJ
    with open(out_path, "w", encoding="utf-8") as out:
        for name, shape in parts:
            if patterns and not any(fnmatch.fnmatchcase(name, p) for p in patterns):
                continue
            BRepMesh_IncrementalMesh(shape, deflection_mm, False, 0.3, True)
            out.write(f"o {name}\n")

            explorer = TopExp_Explorer(shape, TopAbs_FACE)
            missing = 0
            while explorer.More():
                face = TopoDS.Face(explorer.Current())
                loc = TopLoc_Location()
                tri = BRep_Tool.Triangulation_s(face, loc)
                if tri is None:
                    missing += 1
                else:
                    trsf = loc.Transformation()
                    for i in range(1, tri.NbNodes() + 1):
                        p = tri.Node(i).Transformed(trsf)
                        out.write(f"v {p.X():.4f} {p.Y():.4f} {p.Z():.4f}\n")
                    flip = face.Orientation() == TopAbs_REVERSED
                    for i in range(1, tri.NbTriangles() + 1):
                        a, b, c = tri.Triangle(i).Get()
                        if flip:
                            b, c = c, b
                        out.write(f"f {a + offset} {b + offset} {c + offset}\n")
                    offset += tri.NbNodes()
                explorer.Next()
            if missing:
                print(f"warning: {name}: {missing} faces didn't triangulate and are missing, its outline may not close",
                      file=sys.stderr)
            written += 1
    print(f"wrote {written} parts to {out_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("step")
    parser.add_argument("--list", help="write a CSV of leaf parts and their bboxes (in)")
    parser.add_argument("--out", help="write an OBJ of the included parts (mm)")
    parser.add_argument("--include", nargs="*", default=[], help="glob(s) on the assembly path; default all")
    parser.add_argument("--deflection-mm", type=float, default=0.5, help="tessellation chord tolerance")
    args = parser.parse_args()

    parts = list(read_step(args.step))
    print(f"{len(parts)} leaf parts")
    if args.list:
        write_list(parts, args.list)
    if args.out:
        write_obj(parts, args.out, args.include, args.deflection_mm)


if __name__ == "__main__":
    main()
