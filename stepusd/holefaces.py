"""Read faces with thousands of holes without OCCT's quadratic slowdown.

Measured on a client's machine (`all in one_fu_0044.step`, a Fusion
export): 185 s of the 187 s STEP transfer went into TWO faces of one part --
the drum of a wire basket, two cylindrical faces each carrying 1 outer loop and
3,927 holes where the wires pass through. Everything else in the file (134
parts, 6,300 faces) transfers in 1.8 s.

The cost is quadratic in the holes of ONE face (500 holes 1.1 s, 1,000 3.1 s,
2,000 10.7 s, 3,927 ~60 s) and it is NOT in shape healing: with every
ShapeFix switch off, and with the whole shape-processing sequence off, the
single face still takes the same time. It sits in OCCT's own translation of the
face -- Fusion writes no PCURVEs, so every hole edge needs a 2D curve computed
on the cylinder, and each of those looks at every loop already on the face.
There is no parameter for it.

So the face is read WITHOUT its holes and they are put back afterwards:

1. `strip()` rewrites the STEP text so a face with more than `MIN_HOLES`
   bounds keeps only its FACE_OUTER_BOUND. The hole edges do not go away --
   they belong to the neighbouring faces too (the wires), so OCCT still
   builds them, shared, in the same transfer.
2. `restore()` finds them on the result: after stripping they are exactly the
   edges that only ONE face uses. It chains them into loops, picks the face
   each loop lies on, gives each edge its 2D curve against the hole-less face
   (cheap: that face has only its outer loop) and adds the loops back.

Anything that does not add up exactly -- a loop that will not close, a loop on
no face or on two, a count that differs from what was stripped, a free edge
left over -- makes the caller fall back to reading the ORIGINAL file the slow
way. This path is a speed-up, never a different answer.
"""
from __future__ import annotations

import os
import re

#: Faces with more bounds than this are stripped. Below a few hundred holes
#: the quadratic term costs well under a second, so the detour is not worth it.
MIN_HOLES = 200

#: print a per-phase breakdown of restore()
TIMING = False

_FACE = re.compile(
    r"#(\d+)\s*=\s*ADVANCED_FACE\s*\(\s*'([^']*)'\s*,\s*\(([^)]*)\)")
_OUTER = re.compile(r"#(\d+)\s*=\s*FACE_OUTER_BOUND\b")
_REF = re.compile(r"#(\d+)")


def scan(text: str):
    """[(face id, n bounds, outer bound id)] for faces worth stripping."""
    hits = []
    for m in _FACE.finditer(text):
        if m.group(3).count("#") <= MIN_HOLES:
            continue
        hits.append(m)
    if not hits:
        return []
    outers = {int(m.group(1)) for m in _OUTER.finditer(text)}
    out = []
    for m in hits:
        refs = [int(x) for x in _REF.findall(m.group(3))]
        ob = [r for r in refs if r in outers]
        if len(ob) == 1:
            out.append((m, len(refs), ob[0]))
        elif not ob:
            # No FACE_OUTER_BOUND at all -- OCCT's own writer never uses it.
            # Guess the first bound. A wrong guess cannot slip through: the
            # hole-less face is then a hole-sized patch, none of the other
            # loops lies inside it, restore() declines, and the reader falls
            # back to the slow read.
            out.append((m, len(refs), refs[0]))
    return out


def strip(path: str, out_path: str) -> int:
    """Write a copy of the STEP with the holes taken off big faces.

    Returns the number of holes removed (0 = nothing to do, no file written).
    """
    with open(path, "rb") as f:
        raw = f.read()
    text = raw.decode("latin-1")         # byte-exact round trip
    hits = scan(text)
    if not hits:
        return 0
    parts, last, holes = [], 0, 0
    for m, n, ob in hits:
        a, b = m.span(3)
        parts.append(text[last:a])
        parts.append(f"#{ob}")
        last = b
        holes += n - 1
    parts.append(text[last:])
    with open(out_path, "wb") as f:
        f.write("".join(parts).encode("latin-1"))
    return holes


# ---------------------------------------------------------------------------
# putting the holes back
# ---------------------------------------------------------------------------

def _free_edges(solid):
    """Edges used by exactly one face, with their orientation AS SEEN FROM THE
    SHELL (TopExp_Explorer composes face and wire orientations)."""
    from OCP.TopAbs import TopAbs_ShapeEnum as T
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    uses = {}
    fe = TopExp_Explorer(solid, T.TopAbs_FACE)
    while fe.More():
        face = fe.Current()
        ee = TopExp_Explorer(face, T.TopAbs_EDGE)
        while ee.More():
            e = TopoDS.Edge_s(ee.Current())
            uses.setdefault(hash(e), []).append(e)
            ee.Next()
        fe.Next()
    return [v[0] for v in uses.values() if len(v) == 1]


def _loops(edges):
    """Group edges into closed loops by shared vertices."""
    from OCP.TopExp import TopExp
    parent = {}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    ends = []
    for e in edges:
        v1, v2 = TopExp.FirstVertex_s(e), TopExp.LastVertex_s(e)
        k1, k2 = hash(v1), hash(v2)
        for k in (k1, k2):
            parent.setdefault(k, k)
        parent[find(k1)] = find(k2)
        ends.append((k1, k2))
    groups = {}
    for e, (k1, _k2) in zip(edges, ends):
        groups.setdefault(find(k1), []).append(e)
    # a closed loop visits every vertex an even number of times
    out = []
    for g in groups.values():
        deg = {}
        for e in g:
            for v in (TopExp.FirstVertex_s(e), TopExp.LastVertex_s(e)):
                k = hash(v)
                deg[k] = deg.get(k, 0) + 1
        if any(d % 2 for d in deg.values()):
            return None                  # an open chain: not a hole
        out.append(g)
    return out


def _host(loop, faces, tol, cache):
    """The one face the loop lies INSIDE, or None.

    Lying on the face's surface is not enough: Benn's drum is one cylinder
    split into two faces, so every hole lies on both surfaces and only the
    face's own outline says which half it belongs to. The hosts have had
    their holes stripped, so the classifier sees only the outer loop, and it
    is built once per face (`cache`) -- rebuilding it per loop was 14 s."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
    from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf
    from OCP.TopAbs import TopAbs_State
    from OCP.gp import gp_Pnt2d
    pts = []
    for e in loop[:3]:
        c = BRepAdaptor_Curve(e)
        for t in (0.3, 0.7):
            pts.append(c.Value(c.FirstParameter()
                               + t * (c.LastParameter() - c.FirstParameter())))
    found = None
    for f in faces:
        s = BRep_Tool.Surface_s(f)
        uv = None
        for p in pts:
            pr = GeomAPI_ProjectPointOnSurf(p, s)
            if pr.NbPoints() == 0 or pr.LowerDistance() > tol:
                uv = None
                break
            if uv is None:
                uv = pr.LowerDistanceParameters()
        if uv is None:
            continue
        k = hash(f)
        if k not in cache:
            cache[k] = BRepTopAdaptor_FClass2d(f, tol)
        st = cache[k].Perform(gp_Pnt2d(*uv), True)
        if st not in (TopAbs_State.TopAbs_IN, TopAbs_State.TopAbs_ON):
            continue
        if found is not None:
            return None                  # genuinely ambiguous
        found = f
    return found


def _faces(shape):
    from OCP.TopAbs import TopAbs_ShapeEnum as T
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    out, seen = [], set()
    fe = TopExp_Explorer(shape, T.TopAbs_FACE)
    while fe.More():
        f = TopoDS.Face_s(fe.Current())
        if hash(f) not in seen:
            seen.add(hash(f))
            out.append(f)
        fe.Next()
    return out


def _hole_wire(loop, host_fwd, tol, ubox):
    """A wire through the loop's edges, with 2D curves on the host, running
    the way a HOLE must (clockwise in the host's UV).

    `ubox` is the host's (umin, umax). A hole sitting across a periodic
    surface's u = 0 / 2*pi line comes back with one edge near 6.28 and the
    other near 0 -- torn in two in parameter space. On Benn's drum that was 32
    holes, each one silently costing ~625 mm2 of area instead of 3.14. So the
    wire is made continuous (`FixShifted`) and then moved by whole periods
    until it sits inside the face's own u range, where the mesher expects it.
    """
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.ShapeAnalysis import ShapeAnalysis
    from OCP.ShapeFix import ShapeFix_Edge, ShapeFix_Wire
    from OCP.TopoDS import TopoDS, TopoDS_Wire
    from OCP.TopAbs import TopAbs_Orientation as O, TopAbs_ShapeEnum as T
    from OCP.TopExp import TopExp_Explorer
    from OCP.gp import gp_Vec2d
    b = BRep_Builder()
    sfe = ShapeFix_Edge()
    w = TopoDS_Wire()
    b.MakeWire(w)
    for e in loop:
        e = TopoDS.Edge_s(e.Oriented(O.TopAbs_FORWARD))
        sfe.FixAddPCurve(e, host_fwd, False, tol)
        b.Add(w, e)
    sfw = ShapeFix_Wire(w, host_fwd, tol)
    sfw.FixReorder()
    sfw.FixConnected()
    sfw.FixShifted()
    w = sfw.Wire()
    w.Closed(True)

    surf = BRep_Tool.Surface_s(host_fwd)
    if surf.IsUPeriodic():
        per = surf.UPeriod()
        edges, us = [], []
        ee = TopExp_Explorer(w, T.TopAbs_EDGE)
        while ee.More():
            e = TopoDS.Edge_s(ee.Current())
            c = BRep_Tool.CurveOnSurface_s(e, host_fwd, 0.0, 0.0)
            f0, f1 = BRep_Tool.Range_s(e)
            for k in range(5):
                us.append(c.Value(f0 + (f1 - f0) * k / 4).X())
            edges.append(e)
            ee.Next()
        lo, hi = min(us), max(us)
        if hi - lo > per / 2:
            raise ValueError("hole still torn across the seam")
        mid = 0.5 * (lo + hi)
        shift = 0.0
        while mid + shift < ubox[0]:
            shift += per
        while mid + shift > ubox[1]:
            shift -= per
        if shift:
            for e in edges:
                c = BRep_Tool.CurveOnSurface_s(e, host_fwd, 0.0, 0.0)
                c2 = c.Translated(gp_Vec2d(shift, 0.0))
                b.UpdateEdge(e, c2, host_fwd, BRep_Tool.Tolerance_s(e))
    # a face holding only this wire: if that wire reads as an OUTER bound
    # (counter-clockwise), the hole must run the other way
    probe = TopoDS.Face_s(host_fwd.EmptyCopied())
    b.Add(probe, w)
    if ShapeAnalysis.IsOuterBound_s(probe):
        w = TopoDS.Wire_s(w.Reversed())
    return w


def restore(shape, expected: int | None = None):
    """Put the stripped holes back into one part's shape.

    `shape` is everything OCCT made for the part -- after stripping, healing
    has typically split it into the drum (a solid) plus every wire as a loose
    shell, because nothing joins them any more. Returns (list of solids,
    holes restored, {hash(new face): the hole-less face it replaced}), or
    (None, None, reason) when anything does not add up. `expected`, when
    given, must equal the number of loops found.
    """
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.ShapeFix import ShapeFix_Edge
    from OCP.TopAbs import TopAbs_Orientation as O, TopAbs_ShapeEnum as T
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS, TopoDS_Shell

    import time
    clock = [time.perf_counter()]

    def _t(what):
        if TIMING:
            now = time.perf_counter()
            print(f"  restore: {what} {now - clock[0]:.2f}s", flush=True)
            clock[0] = now

    # A solid with an internal void has two shells, and the component walk
    # below would turn the void into a solid of its own. Not worth getting
    # clever about: decline, and the caller reads the file the slow way.
    so = TopExp_Explorer(shape, T.TopAbs_SOLID)
    while so.More():
        n = 0
        se = TopExp_Explorer(so.Current(), T.TopAbs_SHELL)
        while se.More():
            n += 1
            se.Next()
        if n > 1:
            return None, None, "a solid with more than one shell"
        so.Next()

    faces = _faces(shape)
    free = _free_edges(shape)
    if not free:
        return None, None, "no free edges"
    loops = _loops(free)
    if loops is None:
        return None, None, "free edges do not close into loops"
    if expected is not None and len(loops) != expected:
        return None, None, f"{len(loops)} loops, stripped {expected}"
    tol = max(BRep_Tool.Tolerance_s(e) for e in free) * 10 + 1e-4

    # Candidate hosts, with their boxes computed ONCE: testing every loop
    # against every face was 7,854 x 3,964 surface projections, 330 s.
    loop_edges = {hash(e) for e in free}
    cands = []
    for f in faces:
        ee = TopExp_Explorer(f, T.TopAbs_EDGE)
        touches = False
        while ee.More():
            if hash(ee.Current()) in loop_edges:
                touches = True        # a hole's host carries none of its edges
                break
            ee.Next()
        if not touches:
            fb = Bnd_Box()
            BRepBndLib.Add_s(f, fb, False)
            fb.Enlarge(tol)
            cands.append((f, fb))
    _t("candidates")

    by_host, fclass = {}, {}
    for lp in loops:
        lb = Bnd_Box()
        for e in lp:
            BRepBndLib.Add_s(e, lb, False)
        near = [f for f, fb in cands if not fb.IsOut(lb)]
        h = _host(lp, near, tol, fclass)
        if h is None:
            return None, None, "a loop lies on no face, or on two"
        by_host.setdefault(hash(h), (h, []))[1].append(lp)
    _t("hosts")

    b = BRep_Builder()
    replaced = {}
    for key, (host, lps) in by_host.items():
        fwd = TopoDS.Face_s(host.Oriented(O.TopAbs_FORWARD))
        new = TopoDS.Face_s(fwd.EmptyCopied())
        we = TopExp_Explorer(fwd, T.TopAbs_WIRE)
        while we.More():
            b.Add(new, we.Current())
            we.Next()
        from OCP.BRepTools import BRepTools
        u0, u1, _v0, _v1 = BRepTools.UVBounds_s(fwd)
        for lp in lps:
            try:
                b.Add(new, _hole_wire(lp, fwd, tol, (u0, u1)))
            except ValueError as ex:
                return None, None, str(ex)
        sfe = ShapeFix_Edge()
        ee = TopExp_Explorer(new, T.TopAbs_EDGE)
        while ee.More():
            sfe.FixSameParameter(TopoDS.Edge_s(ee.Current()))
            ee.Next()
        replaced[key] = TopoDS.Face_s(new.Oriented(host.Orientation()))
    _t("hole wires")

    # Join everything again and orient it ourselves. OCCT's ShapeFix_Shell
    # and ShapeFix_Solid both do it, and both are quadratic on a face with
    # thousands of holes: 160 s and 178 s on the drum. Here it is a walk over
    # shared edges -- a consistent shell uses every edge exactly twice, in
    # opposite directions, so a face whose shared edge runs the SAME way as
    # its neighbour's is flipped. Faces that came out of a SOLID seed the walk:
    # healing already oriented those outward.
    allf = [replaced.get(hash(f), f) for f in faces]
    in_solid = set()
    so = TopExp_Explorer(shape, T.TopAbs_SOLID)
    while so.More():
        fe = TopExp_Explorer(so.Current(), T.TopAbs_FACE)
        while fe.More():
            in_solid.add(hash(fe.Current()))
            fe.Next()
        so.Next()

    edge_use = {}                     # edge -> [(face index, reversed?)]
    for i, f in enumerate(allf):
        ee = TopExp_Explorer(f, T.TopAbs_EDGE)
        while ee.More():
            e = ee.Current()
            edge_use.setdefault(hash(e), []).append(
                (i, e.Orientation() == O.TopAbs_REVERSED))
            ee.Next()
    nbrs = [[] for _ in allf]
    for uses in edge_use.values():
        if len(uses) == 1:
            return None, None, "free edges left after restoring"
        if len(uses) == 2:
            (a, ra), (c, rc) = uses
            if a == c:
                continue              # a seam: one face, both directions
            # flip relation: same direction means one of the two must turn
            nbrs[a].append((c, ra == rc))
            nbrs[c].append((a, ra == rc))
        else:
            return None, None, "an edge is shared by more than two faces"
    _t("edge map")

    flip = [None] * len(allf)
    order = sorted(range(len(allf)),
                   key=lambda i: hash(faces[i]) not in in_solid)
    comps = []
    for seed in order:
        if flip[seed] is not None:
            continue
        flip[seed] = False
        comp, stack = [seed], [seed]
        while stack:
            a = stack.pop()
            for c, same in nbrs[a]:
                want = flip[a] ^ same
                if flip[c] is None:
                    flip[c] = want
                    comp.append(c)
                    stack.append(c)
                elif flip[c] != want:
                    return None, None, "the restored shell cannot be oriented"
        comps.append(comp)
    _t("orientation")

    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    from OCP.TopoDS import TopoDS_Solid
    solids = []
    for comp in comps:
        sh = TopoDS_Shell()
        b.MakeShell(sh)
        for i in comp:
            f = allf[i]
            b.Add(sh, f.Reversed() if flip[i] else f)
        sh.Closed(True)
        sol = TopoDS_Solid()
        b.MakeSolid(sol)
        b.Add(sol, sh)
        # A component seeded from a face of a healed SOLID is already outward.
        # Only a component made purely of loose shells needs the volume sign
        # -- 7.6 s on the drum, so it is not paid when it is not needed.
        if hash(faces[comp[0]]) not in in_solid:
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(sol, g, 1e-6, True)
            if g.Mass() < 0:
                sol = TopoDS.Solid_s(sol.Reversed())
        solids.append(sol)
    _t("solids")
    alias = {hash(new): host for (host, _l), new in
             ((by_host[k], replaced[k]) for k in replaced)}
    return solids, sum(len(v[1]) for v in by_host.values()), alias
