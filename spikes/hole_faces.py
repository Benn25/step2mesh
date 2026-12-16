"""Faces with hundreds of holes: the fast read must equal the slow read.

Benn's wire basket (a client machine, `all in one_fu_0044.step`) had two drum
faces with 3,927 holes each, and OCCT's STEP translation is quadratic in the
holes of one face: 185 s of a 187 s read. stepusd.holefaces reads those faces
without their holes and puts the holes back (see its docstring).

This builds a stand-in that needs no client file: a perforated TUBE, written
the way Fusion writes it -- no PCURVEs (which is what makes the read slow at
all: OCCT's own writer includes them and the same file then reads fast either
way), every hole split into two edges, and the skin cylinders' parameter
origin moved off the seam so u = 0 runs through the middle of the face, where
a row of holes straddles it.

HONEST LIMIT: on Benn's drum, 32 holes straddling u = 0 came back torn (one
edge's 2D curve near 6.28, the other near 0) and each silently cost the face
~200x its own area, until `_hole_wire` learned to make the wire continuous.
This fixture reproduces the SITUATION but not the tear -- OCCT handles these
edges cleanly, and the test passes with that fix removed. The evidence for
the fix is the real file: both drum faces match the slow read's area to
0.01 mm2. Keep that in mind before deleting it as dead code.

Asserts:
  * the fast read strips holes and restores every one of them;
  * faces, wires, edges, volume and area per body equal the slow read;
  * if the restore fails, the reader falls back to the slow read and the
    document is still identical;
  * both versions tessellate watertight, with the same polygon count.
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.STEPControl import STEPControl_Writer, STEPControl_StepModelType
from OCP.TopTools import TopTools_ListOfShape
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopAbs import TopAbs_ShapeEnum as T
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

from stepusd import holefaces
from stepusd.reader import StepDocument
from stepusd.tessellate import tessellate, MeshParams

OUT = os.path.join(HERE, "out")
FIX = os.path.join(OUT, "perforated_tube.step")

R_OUT, R_IN, LENGTH = 50.0, 47.0, 120.0
AROUND, ALONG, HOLE_R = 40, 15, 1.2          # 600 holes per skin


def make_fixture():
    if os.path.exists(FIX):
        return
    os.makedirs(OUT, exist_ok=True)
    outer = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
                                     R_OUT, LENGTH).Shape()
    inner = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)),
                                     R_IN, LENGTH + 2).Shape()
    tube = BRepAlgoAPI_Cut(outer, inner).Shape()
    b = BRep_Builder()
    tools = TopoDS_Compound()
    b.MakeCompound(tools)
    for i in range(AROUND):
        a = 2 * math.pi * i / AROUND          # i = 0 sits ON the seam (u = 0)
        d = gp_Dir(math.cos(a), math.sin(a), 0)
        for j in range(ALONG):
            z = LENGTH * (j + 0.5) / ALONG
            c = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, z), d),
                                         HOLE_R, R_OUT + 5).Shape()
            b.Add(tools, c)
    args, tl = TopTools_ListOfShape(), TopTools_ListOfShape()
    args.Append(tube)
    tl.Append(tools)
    cut = BRepAlgoAPI_Cut()
    cut.SetArguments(args)
    cut.SetTools(tl)
    cut.Build()
    # Each hole is one closed edge out of the boolean; Fusion writes it as TWO
    # (7,989 edges for 3,927 holes on Benn's drum), and a hole torn across
    # u = 0 needs one edge on each side of it. Split them the same way.
    from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideClosedEdges
    div = ShapeUpgrade_ShapeDivideClosedEdges(cut.Shape())
    div.SetNbSplitPoints(1)
    div.Perform()
    w = STEPControl_Writer()
    # Fusion writes NO 2D curves (PCURVEs), and that is what makes the read
    # quadratic -- OCCT has to compute every hole edge's curve on the face.
    # OCCT's writer includes them by default, so turn that off (it must be
    # set AFTER the writer exists, or it silently does nothing).
    from OCP.Interface import Interface_Static
    if not Interface_Static.SetIVal_s("write.surfacecurve.mode", 0):
        raise RuntimeError("could not turn PCURVE output off")
    w.Transfer(div.Result(), STEPControl_StepModelType.STEPControl_AsIs)
    w.Write(FIX)
    _move_param_origin(FIX)


def _move_param_origin(path):
    """Point each skin cylinder's parameter origin the OTHER way.

    The surface is the same set of points, but u = 0 now lies at 180 degrees,
    in the middle of the face, while the face's seam edge stays at 0 degrees.
    That is the situation on Benn's drum (face range pi..3pi) and the one that
    produced holes torn across u = 0 / 2*pi; a plain OCCT cylinder has u = 0
    on its own seam, where no hole can straddle it."""
    import re
    txt = open(path, encoding="latin-1").read()
    ents = {int(m.group(1)): m.group(2) for m in
            re.finditer(r"#(\d+)\s*=\s*(.*?);\s*(?=#|ENDSEC)", txt, re.S)}
    nxt = max(ents) + 1
    extra = []
    for i, t in list(ents.items()):
        m = re.match(r"CYLINDRICAL_SURFACE\('[^']*',#(\d+),([\d.E+-]+)\)", t)
        if not m or abs(float(m.group(2)) - HOLE_R) < 1e-6:
            continue                       # skip the hole walls
        ax = int(m.group(1))
        loc, axis, ref = map(int, re.findall(r"#(\d+)", ents[ax]))
        comps = re.findall(r"[-\d.E+]+", ents[ref].split("(", 2)[2])
        neg = ",".join(repr(-float(c)) for c in comps[:3])
        extra.append(f"#{nxt} = DIRECTION('',({neg}));")
        new_ax = f"AXIS2_PLACEMENT_3D('',#{loc},#{axis},#{nxt})"
        txt = re.sub(rf"#{ax}\s*=\s*AXIS2_PLACEMENT_3D\([^;]*;",
                     f"#{ax} = {new_ax};", txt)
        nxt += 1
    if len(extra) != 2:
        raise RuntimeError(f"expected 2 skin cylinders, patched {len(extra)}")
    # new entities go at the end of the DATA section (the first ENDSEC closes
    # the HEADER, so take the last one)
    k = txt.rindex("ENDSEC;")
    txt = txt[:k] + "\n".join(extra) + "\n" + txt[k:]
    open(path, "w", encoding="latin-1").write(txt)


def stats(shape):
    c = {}
    for k in (T.TopAbs_FACE, T.TopAbs_WIRE, T.TopAbs_EDGE):
        m = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, k, m)
        c[k] = m.Extent()
    v = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, v, 1e-6, True)
    a = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, a, 1e-6, True)
    return c[T.TopAbs_FACE], c[T.TopAbs_WIRE], c[T.TopAbs_EDGE], \
        round(v.Mass(), 3), round(a.Mass(), 3)


def bodies(doc):
    return [b for p in doc.protos.values() for b in p.bodies]


def main():
    make_fixture()
    fails = []

    t = time.perf_counter()
    fast = StepDocument(FIX)
    t_fast = time.perf_counter() - t
    t = time.perf_counter()
    slow = StepDocument(FIX, strip_holes=False)
    t_slow = time.perf_counter() - t
    print(f"fast read {t_fast:.2f}s   slow read {t_slow:.2f}s   "
          f"holes stripped {fast.holes_stripped} restored {fast.holes_restored}")
    # the holes the seam passes through become part of the outline, so
    # somewhat fewer than 2 * AROUND * ALONG are genuine holes
    if fast.holes_stripped < 2 * (AROUND - 2) * ALONG:
        fails.append(f"expected ~{2 * AROUND * ALONG} holes stripped, "
                     f"got {fast.holes_stripped}")
    if fast.holes_restored != fast.holes_stripped:
        fails.append("not every stripped hole was restored")

    sf = [stats(b) for b in bodies(fast)]
    ss = [stats(b) for b in bodies(slow)]
    print("fast", sf)
    print("slow", ss)
    if sf != ss:
        fails.append("fast read differs from slow read")

    # a restore that fails must fall back to the slow read, not ship a hole
    real = holefaces.restore
    holefaces.restore = lambda *a, **k: (None, None, "forced")
    try:
        fb = StepDocument(FIX)
    finally:
        holefaces.restore = real
    sb = [stats(b) for b in bodies(fb)]
    print(f"forced failure: stripped {fb.holes_stripped} restored "
          f"{fb.holes_restored}", sb)
    if sb != ss or fb.holes_stripped != 0:
        fails.append("fallback did not reproduce the slow read")

    for d, a in ((0.6, 20), (0.25, 18), (0.15, 25)):
        p = MeshParams(deflection=d, angle_deg=a)
        mf = tessellate(bodies(fast)[0], p)
        ms = tessellate(bodies(slow)[0], p)
        print(f"{d}/{a}: fast polys {len(mf.faces)} open {mf.open_edges} "
              f"nonman {mf.nonmanifold_edges} wind {mf.winding_errors} | "
              f"slow polys {len(ms.faces)} open {ms.open_edges}")
        if mf.open_edges or mf.nonmanifold_edges or mf.winding_errors:
            fails.append(f"fast mesh not watertight at {d}/{a}")
        if abs(len(mf.faces) - len(ms.faces)) > 0.01 * len(ms.faces):
            fails.append(f"polygon counts differ at {d}/{a}")

    if fails:
        print("FAILED:")
        for f in fails:
            print("  -", f)
        sys.exit(1)
    print("PASSED")


if __name__ == "__main__":
    main()
