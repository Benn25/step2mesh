"""Make bodies instances of ONE geometry: mesh it once, place it N times.

Benn: "even if we have the same screw 20 times, if the step file doesnt see it
as instances of the same geometry, the system has to mesh all the parts
separately N times. my goal is to mesh only one, then propagate this result to
every other instances." On the SKF assembly 167 of 216 bodies are duplicates,
in 42 groups, and STEP knows nothing of it: they are bodies inside four flat
parts, each with its geometry baked in place.

Two things have to be solved, and they are his:

1. **Every body needs an ORIGIN and ORIENTATION of its own** (`canonical_frame`).
   A screw is a revolution: if the body has a dominant axis -- coaxial
   cylinders, cones, tori, surfaces of revolution, taken EXACTLY from the
   B-rep, not fitted to a mesh -- the origin goes on that axis at the body's
   centre and Z runs along it. Otherwise the centroid and principal axes,
   which is Blender's "origin to geometry" with an orientation added.
2. **Every copy must be oriented like the master** (`match`). The frames only
   pin the axis; the rotation about it, and which way the axis points, come
   from OVERLAYING the copy on the master: a search over the angle (and the
   flip), then refined. When the two bodies' B-rep vertices correspond one to
   one, the result is SNAPPED to them with a least-squares fit, which makes it
   exact to floating point; otherwise the overlay stands.

Every match is VERIFIED against the sampling noise of the bodies themselves,
so a mirror image (same area, same inertia, not the same part) is refused
rather than forced into place.

Transforms are 4x4 numpy arrays, column-vector convention (translation in the
last column), in the millimetres of the body's own part.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

AXIS_SHARE = 0.25          # a shared axis must carry this share of the area


@dataclass
class BodyInfo:
    pts: np.ndarray            # area-uniform surface samples (N x 3)
    check: np.ndarray          # a SECOND, independent sampling (verification)
    area: float
    centroid: np.ndarray
    cov_eig: np.ndarray        # sorted eigenvalues of the sample covariance
    diag: float
    vertices: np.ndarray       # exact B-rep vertex positions
    tris: np.ndarray = None    # the sampling mesh (M x 3 x 3), for exact distances
    deflection: float = 0.0    # its chordal tolerance
    axis: tuple | None = None  # (point, unit dir, area share) or None
    frame: np.ndarray = field(default=None)   # 4x4 canonical frame
    mass: float = 0.0          # EXACT volume (solid) or area (shell), from the B-rep
    moments: np.ndarray = None # EXACT principal moments, sorted
    axes: np.ndarray = None    # EXACT principal axes (columns), matching `moments`
    mass_centre: np.ndarray = None
    shape: object = None       # the body itself, for exact distance checks


# ---------------------------------------------------------------- sampling

def _mesh_triangles(shape, diag, deflection=None):
    """Coarse OCCT triangulation of a COPY of the shape -- the original may be
    in use by a tessellation worker, and two meshers on one shape crash."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_ShapeEnum, TopAbs_Orientation
    from OCP.TopoDS import TopoDS
    cp = BRepBuilderAPI_Copy(shape).Shape()
    BRepMesh_IncrementalMesh(cp, deflection or max(diag * 0.002, 1e-4), False,
                             0.35, True)
    tri_pts = []
    exp = TopExp_Explorer(cp, TopAbs_ShapeEnum.TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        exp.Next()
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        nodes = np.array([[p.X(), p.Y(), p.Z()] for p in
                          (tri.Node(i).Transformed(tr)
                           for i in range(1, tri.NbNodes() + 1))])
        idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
        tri_pts.append(nodes[idx])
    if not tri_pts:
        return np.zeros((0, 3, 3))
    return np.concatenate(tri_pts)


def _sample(tris, n, seed):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    areas = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    p = areas / areas.sum()
    rng = np.random.default_rng(seed)
    k = rng.choice(len(tris), size=n, p=p)
    u, v = rng.random(n), rng.random(n)
    swap = u + v > 1
    u[swap], v[swap] = 1 - u[swap], 1 - v[swap]
    return a[k] + (b[k] - a[k]) * u[:, None] + (c[k] - a[k]) * v[:, None], areas


def _vertices(shape):
    from OCP.TopExp import TopExp
    from OCP.TopAbs import TopAbs_ShapeEnum
    from OCP.TopTools import TopTools_IndexedMapOfShape
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool
    m = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_ShapeEnum.TopAbs_VERTEX, m)
    out = []
    for i in range(1, m.Extent() + 1):
        p = BRep_Tool.Pnt_s(TopoDS.Vertex_s(m.FindKey(i)))
        out.append((p.X(), p.Y(), p.Z()))
    return np.array(out) if out else np.zeros((0, 3))


def _dominant_axis(shape, diag):
    """The axis shared by the most surface area, read EXACTLY from the
    analytic surfaces: (point, unit direction, share of the total area)."""
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_ShapeEnum
    from OCP.TopoDS import TopoDS
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_SurfaceType as ST
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    groups = []           # [point, dir, area]
    total = 0.0
    tol = max(diag * 1e-4, 1e-5)
    exp = TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        exp.Next()
        g = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, g)
        a = abs(g.Mass())
        total += a
        s = BRepAdaptor_Surface(face)
        t = s.GetType()
        try:
            if t == ST.GeomAbs_Cylinder:
                ax = s.Cylinder().Axis()
            elif t == ST.GeomAbs_Cone:
                ax = s.Cone().Axis()
            elif t == ST.GeomAbs_Torus:
                ax = s.Torus().Axis()
            elif t == ST.GeomAbs_SurfaceOfRevolution:
                ax = s.AxeOfRevolution()
            else:
                continue
        except Exception:
            continue
        p = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        for grp in groups:
            if abs(abs(grp[1] @ d) - 1.0) < 1e-6:
                off = p - grp[0]
                if np.linalg.norm(off - (off @ grp[1]) * grp[1]) < tol:
                    grp[2] += a
                    break
        else:
            groups.append([p, d, a])
    if not groups or total <= 0:
        return None
    best = max(groups, key=lambda g: g[2])
    return best[0], best[1] / np.linalg.norm(best[1]), best[2] / total


def analyse(shape, n=4000) -> BodyInfo | None:
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    bb = Bnd_Box()
    BRepBndLib.Add_s(shape, bb)
    x0, y0, z0, x1, y1, z1 = bb.Get()
    diag = math.dist((x0, y0, z0), (x1, y1, z1))
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, g)
    true_area = abs(g.Mass())
    # The sampling mesh must cover EVERY face. OCCT sometimes under-meshes a
    # face outright (the "silent killer" -- a void, no error), and a body
    # sampled with a face missing looks like a different part: 3 of 125 SKF
    # copies were refused that way (one measured 3,791 mm2 of 5,615). The
    # defect has a deflection cliff and coarser works, so step coarser until
    # the mesh carries the B-rep's own area.
    best = None
    for f in (0.001, 0.003, 0.008, 0.02):
        d_try = max(diag * f, 1e-4)
        t_try = _mesh_triangles(shape, diag, d_try)
        if len(t_try) == 0:
            continue
        a, b, c = t_try[:, 0], t_try[:, 1], t_try[:, 2]
        gap = abs(0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1).sum()
                  - true_area) / max(true_area, 1e-12)
        if best is None or gap < best[0]:
            best = (gap, t_try, d_try)
        if gap <= 0.01:
            break
    if best is None:
        return None
    # still short on every setting: use the closest; the match will verify
    _gap, tris, defl = best
    pts, areas = _sample(tris, n, seed=1)
    check, _ = _sample(tris, n, seed=2)
    c = pts.mean(axis=0)
    eig = np.sort(np.linalg.eigvalsh(np.cov((pts - c).T)))
    info = BodyInfo(pts=pts, check=check, area=float(true_area), centroid=c,
                    cov_eig=eig, diag=diag, vertices=_vertices(shape),
                    tris=tris, deflection=defl, shape=shape)
    # EXACT fingerprint and principal axes from the B-rep. Sampled statistics
    # are skewed whenever OCCT under-meshes a face: 4 identical SKF copies
    # (exact volume and moments equal to 0.001%) were refused on sampled
    # moments 5% apart.
    from OCP.GProp import GProp_GProps as _G
    g2 = _G()
    try:
        if shape.ShapeType().name == "TopAbs_SOLID":
            BRepGProp.VolumeProperties_s(shape, g2, 1e-6, True)
        else:
            BRepGProp.SurfaceProperties_s(shape, g2, 1e-6, True)
        pp = g2.PrincipalProperties()
        mom = np.array(pp.Moments())
        ax = [pp.FirstAxisOfInertia(), pp.SecondAxisOfInertia(),
              pp.ThirdAxisOfInertia()]
        axes = np.array([[v.X(), v.Y(), v.Z()] for v in ax]).T
        o = np.argsort(mom)
        info.mass, info.moments, info.axes = abs(g2.Mass()), mom[o], axes[:, o]
        cm = g2.CentreOfMass()
        info.mass_centre = np.array([cm.X(), cm.Y(), cm.Z()])
    except Exception:
        pass
    ax = _dominant_axis(shape, diag)
    if ax is not None and ax[2] >= AXIS_SHARE:
        info.axis = ax
    info.frame = canonical_frame(info)
    return info


# ---------------------------------------------------------------- frames

def _frame(origin, x, z):
    z = z / np.linalg.norm(z)
    x = x - (x @ z) * z
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    F = np.eye(4)
    F[:3, 0], F[:3, 1], F[:3, 2], F[:3, 3] = x, y, z, origin
    return F


def _any_perp(z):
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    return a - (a @ z) * z


def canonical_frame(info: BodyInfo) -> np.ndarray:
    """Origin and orientation of a body, from its own geometry.

    With a dominant axis: origin = the centroid projected onto that axis, Z
    along it, pointing toward the end with more material far from the axis
    (the HEAD, on a screw). X is only a first guess here -- `match` settles
    the rotation about Z by overlaying each copy on the master.
    Without one: centroid, principal axes (X the longest, Z the shortest)."""
    pts, c = info.pts, info.centroid
    if info.axis is not None:
        p0, d, _ = info.axis
        if info.mass_centre is not None:
            # EXACT: the samples' mean is biased whenever OCCT leaves a face
            # out of the sampling mesh
            c = info.mass_centre
        o = p0 + ((c - p0) @ d) * d
        rel = pts - o
        t = rel @ d
        r = np.linalg.norm(rel - np.outer(t, d), axis=1)
        if (r * t).sum() < 0:
            d = -d
        perp = rel - np.outer(rel @ d, d)
        far = perp[np.argmax(np.linalg.norm(perp, axis=1))]
        x = far if np.linalg.norm(far) > 1e-9 else _any_perp(d)
        return _frame(o, x, d)
    if info.axes is not None and info.mass_centre is not None:
        # exact: the axis of the LARGEST moment is the one the mass spreads
        # least along, i.e. the body's thinnest direction -> Z
        c = info.mass_centre
        x, z = info.axes[:, 0], info.axes[:, 2]
    else:
        w, v = np.linalg.eigh(np.cov((pts - c).T))
        x, z = v[:, 2], v[:, 0]
    rel = pts - c
    if ((rel @ x) ** 3).sum() < 0:
        x = -x
    if ((rel @ z) ** 3).sum() < 0:
        z = -z
    return _frame(c, x, z)


# ---------------------------------------------------------------- matching

def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


_FLIP_X = np.diag([1.0, -1.0, -1.0])          # 180 deg about X: Z reversed


def _kabsch(A, B):
    """Rigid R, t minimising |R A + t - B| (rows are points)."""
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1, 1, d])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


WHY = {"last": ""}       # why the last match() refused, for the UI


def _brep_dist(P, shape):
    """Exact distance from each point to the B-rep (slow: only for a few)."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.gp import gp_Pnt
    out = np.empty(len(P))
    for i, p in enumerate(P):
        v = BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, p))).Vertex()
        ex = BRepExtrema_DistShapeShape(v, shape)
        out[i] = ex.Value() if ex.IsDone() else np.inf
    return out


def _apply(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


_TRI_INDEX = {}


def _tri_index(tris):
    """KD-tree over points spread ACROSS each triangle, with the triangle each
    belongs to. Indexing by centroid alone misses the right triangle on long
    slivers -- a point near one end of a cylinder strip is far from its
    centre -- which made points lying ON a mesh measure 1.8 mm from it."""
    from scipy.spatial import cKDTree
    key = id(tris)
    got = _TRI_INDEX.get(key)
    if got is not None and got[0] is tris:
        return got[1], got[2]
    e = np.stack([np.linalg.norm(tris[:, 1] - tris[:, 0], axis=1),
                  np.linalg.norm(tris[:, 2] - tris[:, 1], axis=1),
                  np.linalg.norm(tris[:, 0] - tris[:, 2], axis=1)], axis=1).max(axis=1)
    h = max(np.median(e), 1e-12)
    res = np.clip(np.ceil(e / h).astype(int), 1, 24)
    pts, own = [], []
    for r in np.unique(res):
        sel = np.nonzero(res == r)[0]
        bary = np.array([(i / r, j / r) for i in range(r + 1)
                         for j in range(r + 1 - i)])
        T = tris[sel]
        g = (T[:, None, 0] + (T[:, None, 1] - T[:, None, 0]) * bary[None, :, 0:1]
             + (T[:, None, 2] - T[:, None, 0]) * bary[None, :, 1:2])
        pts.append(g.reshape(-1, 3))
        own.append(np.repeat(sel, len(bary)))
    owner = np.concatenate(own)
    tree = cKDTree(np.concatenate(pts))
    if len(_TRI_INDEX) > 64:
        _TRI_INDEX.clear()
    _TRI_INDEX[key] = (tris, tree, owner)
    return tree, owner


def _point_triangle_dist(P, tris, k=10):
    return _closest_on_triangles(P, tris, k)[0]


def _closest_on_triangles(P, tris, k=10):
    """Exact distance from each point to the nearest of a triangle soup.

    Candidates are the k triangles with the nearest centroids; the distance to
    each is computed exactly (closest point on a triangle, Ericson's regions).
    Used to VERIFY a match: unlike nearest-sample distances it is not limited
    by how densely the surface was sampled, only by the meshes' own chordal
    tolerance."""
    tree, owner = _tri_index(tris)
    k = min(k * 3, len(owner))
    _, near = tree.query(P, k=k)
    idx = owner[near.reshape(len(P), k)]
    A, B, C = tris[idx, 0], tris[idx, 1], tris[idx, 2]      # (N, k, 3)
    p = P[:, None, :]
    ab, ac, ap = B - A, C - A, p - A
    d1, d2 = (ab * ap).sum(-1), (ac * ap).sum(-1)
    bp = p - B
    d3, d4 = (ab * bp).sum(-1), (ac * bp).sum(-1)
    cp = p - C
    d5, d6 = (ab * cp).sum(-1), (ac * cp).sum(-1)
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        den = va + vb + vc
        v = np.where(den != 0, vb / den, 0.0)
        w = np.where(den != 0, vc / den, 0.0)
        q = A + ab * v[..., None] + ac * w[..., None]            # interior
        # vertex regions
        q = np.where(((d1 <= 0) & (d2 <= 0))[..., None], A, q)
        q = np.where(((d3 >= 0) & (d4 <= d3))[..., None], B, q)
        q = np.where(((d6 >= 0) & (d5 <= d6))[..., None], C, q)
        # edge regions
        t_ab = np.clip(d1 / np.where(d1 - d3 != 0, d1 - d3, 1), 0, 1)
        q = np.where(((vc <= 0) & (d1 >= 0) & (d3 <= 0))[..., None],
                     A + ab * t_ab[..., None], q)
        t_ac = np.clip(d2 / np.where(d2 - d6 != 0, d2 - d6, 1), 0, 1)
        q = np.where(((vb <= 0) & (d2 >= 0) & (d6 <= 0))[..., None],
                     A + ac * t_ac[..., None], q)
        bc = C - B
        num = d4 - d3
        t_bc = np.clip(num / np.where(num + d5 - d6 != 0, num + d5 - d6, 1), 0, 1)
        q = np.where(((va <= 0) & (num >= 0) & (d5 - d6 >= 0))[..., None],
                     B + bc * t_bc[..., None], q)
    dist = np.linalg.norm(q - p, axis=-1)
    j = dist.argmin(axis=1)
    rows = np.arange(len(P))
    return dist[rows, j], q[rows, j]


@dataclass
class Match:
    T: np.ndarray              # master part coords -> member part coords
    frame: np.ndarray          # the member's canonical frame, consistent with the master's
    error: float               # p95 surface distance, mm
    noise: float               # p95 of the bodies' own sampling noise, mm
    exact: bool                # snapped to B-rep vertices


def match(master: BodyInfo, member: BodyInfo) -> Match | None:
    """Rigid T with member == T(master), or None if they are not the same part."""
    from scipy.spatial import cKDTree
    # cheap refusals first: a different part almost never has the same area
    # and the same spread in all three directions
    WHY["last"] = ""
    if abs(master.area - member.area) > 0.01 * max(master.area, member.area):
        WHY["last"] = "different surface area"
        return None
    if master.moments is not None and member.moments is not None:
        if abs(master.mass - member.mass) > 1e-3 * max(master.mass, member.mass):
            WHY["last"] = "different volume"
            return None
        if np.any(np.abs(master.moments - member.moments) >
                  1e-3 * master.moments.max()):
            WHY["last"] = "different shape (moments of inertia)"
            return None
    elif np.any(np.abs(master.cov_eig - member.cov_eig) >
                0.03 * master.cov_eig.max() + 1e-9):
        WHY["last"] = "different shape"
        return None
    if (master.axis is None) != (member.axis is None):
        WHY["last"] = "one has a rotation axis, the other not"
        return None

    Fa, Fb = master.frame, member.frame
    A_loc = _apply(np.linalg.inv(Fa), master.pts)      # master in its frame
    tree_a = cKDTree(A_loc)
    B_loc = _apply(np.linalg.inv(Fb), member.pts)
    sub = B_loc[:: max(1, len(B_loc) // 800)]

    def cost(Q, P=sub):
        d, _ = tree_a.query(P @ Q.T)
        return float(np.mean(d))

    # candidate rotations Q, in the MEMBER's local frame, with Q.member ~ master
    cands = []
    if master.axis is not None:
        # Coarse search on few points, then a short refinement: it only has to
        # land within reach of the exact-surface ICP below, which does the
        # precise part. (Searching finely here was 60% of a match's time.)
        coarse = sub[:: 3]
        for flip in (np.eye(3), _FLIP_X):
            angs = np.linspace(0, 2 * math.pi, 120, endpoint=False)
            costs = [cost(_rot_z(a) @ flip, coarse) for a in angs]
            k = int(np.argmin(costs))
            a0, step = angs[k], angs[1] - angs[0]
            for _ in range(2):                      # refine around the best
                fine = np.linspace(a0 - step, a0 + step, 13)
                fc = [cost(_rot_z(a) @ flip) for a in fine]
                a0, step = fine[int(np.argmin(fc))], (fine[1] - fine[0])
            cands.append((min(fc), _rot_z(a0) @ flip, a0, flip, step))
    else:
        for sx in (1, -1):
            for sy in (1, -1):
                Q = np.diag([sx, sy, sx * sy * 1.0])
                cands.append((cost(Q), Q, None, None, None))
    best_c, Q, a0, flip, step = min(cands, key=lambda c: c[0])

    # member frame made consistent with the master's: Q maps it onto the master
    Fb2 = Fb.copy()
    Fb2[:3, :3] = Fb[:3, :3] @ Q.T
    T = Fb2 @ np.linalg.inv(Fa)

    X = master.check[:: max(1, len(master.check) // 1200)]
    Xg = X[:: 2]                                    # the angle search needs fewer
    lim_d = 4.0 * max(master.deflection, member.deflection)

    def trimmed(Tm):
        dist, _q = _closest_on_triangles(_apply(Tm, Xg), member.tris)
        keep = dist <= max(3.0 * float(np.median(dist)), lim_d)
        return float(dist[keep].mean()) if keep.any() else float(dist.mean())

    if master.axis is not None:
        # The axis and the origin on it are EXACT (analytic surfaces + the
        # B-rep's centre of mass), so only the angle about the axis is free.
        # Refining all six degrees of freedom instead let the fit drift along
        # and across the axis on a copy whose sampling mesh had lost a face
        # (0.33 mm on a 52 mm pin). Golden-section on the angle alone.
        def T_of(a):
            F = Fb.copy()
            F[:3, :3] = Fb[:3, :3] @ (_rot_z(a) @ flip).T
            return F @ np.linalg.inv(Fa)
        lo, hi = a0 - step, a0 + step
        g = (math.sqrt(5) - 1) / 2
        c1, c2 = hi - g * (hi - lo), lo + g * (hi - lo)
        f1, f2 = trimmed(T_of(c1)), trimmed(T_of(c2))
        for _ in range(18):                # interval / 5800: far below a micron
            if f1 < f2:
                hi, c2, f2 = c2, c1, f1
                c1 = hi - g * (hi - lo)
                f1 = trimmed(T_of(c1))
            else:
                lo, c1, f1 = c1, c2, f2
                c2 = lo + g * (hi - lo)
                f2 = trimmed(T_of(c2))
        T = T_of((lo + hi) / 2)

    if master.axis is None:
        # free orientation: a few ICP steps on the surfaces
        tree_b = cKDTree(member.pts)
        A = master.pts[:: max(1, len(master.pts) // 1500)]
        for _ in range(10):
            _, j = tree_b.query(_apply(T, A))
            R, t = _kabsch(A, member.pts[j])
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, t

    # Refine on the TRUE surface: move the master's points to their exact
    # closest points on the member's triangles and re-fit, a few times. The
    # search above is scored on random samples and only gets the rotation to
    # a few tenths of a degree; this takes it to the meshes' own precision.
    for _ in range(12 if master.axis is None else 0):
        dist, q = _closest_on_triangles(_apply(T, X), member.tris)
        # TRIMMED: a face OCCT left out of the member's sampling mesh would
        # pull the master's points on it onto the nearest WRONG surface and
        # bias the whole fit (0.22 mm on a 52 mm part, measured). Fit only on
        # correspondences that are plausibly the same surface.
        keep = dist <= max(3.0 * float(np.median(dist)),
                           4.0 * max(master.deflection, member.deflection))
        if keep.sum() < 10:
            keep[:] = True
        R, t = _kabsch(X[keep], q[keep])
        T_new = np.eye(4)
        T_new[:3, :3], T_new[:3, 3] = R, t
        step = np.abs(T_new - T).max()
        T = T_new
        if step < 1e-9 * max(1.0, master.diag):
            break

    # exact snap on the B-rep vertices, when they correspond one to one
    exact = False
    va, vb = master.vertices, member.vertices
    if len(va) >= 3 and len(va) == len(vb):
        d, j = cKDTree(vb).query(_apply(T, va))
        if len(set(j.tolist())) == len(j) and d.max() < 0.01 * master.diag:
            R, t = _kabsch(va, vb[j])
            T2 = np.eye(4)
            T2[:3, :3], T2[:3, 3] = R, t
            res = np.linalg.norm(_apply(T2, va) - vb[j], axis=1).max()
            if res < 1e-6 * master.diag + 1e-7:
                T, exact = T2, True

    # VERIFY: every check point of the master, moved by T, must lie on the
    # member's surface to within the two sampling meshes' chordal tolerance.
    # Exact point-to-triangle distance, so a part that differs by less than
    # the sample spacing (a shorter thread, a missing chamfer) is still caught.
    moved = _apply(T, master.check)
    d = _point_triangle_dist(moved, member.tris)
    noise = 2.0 * max(master.deflection, member.deflection)
    lim = 1.5 * noise + 1e-6 * master.diag
    # Points that look far may only be far from the member's SAMPLING MESH --
    # OCCT sometimes leaves a face out of it. Re-measure those against the
    # exact B-rep before deciding.
    far = np.nonzero(d > lim)[0]
    if 0 < len(far) <= 0.2 * len(d) and member.shape is not None:
        d = d.copy()
        d[far] = _brep_dist(moved[far], member.shape)
    err = float(np.percentile(d, 99))
    if err > lim:
        WHY["last"] = f"does not overlay ({err:.3f} mm off, limit {lim:.3f})"
        return None
    frame = T @ Fa                     # the member's frame = the master's, moved
    return Match(T=T, frame=frame, error=err, noise=noise, exact=exact)


# ---------------------------------------------------------------- meshes

def transform_mesh(m, T):
    """A copy of `m` moved rigidly by T. Normals rotate; topology, face
    sources and every counter carry over -- a sealed master stays sealed."""
    import copy
    out = copy.copy(m)
    R, t = T[:3, :3], T[:3, 3]
    if m.points:
        out.points = (np.asarray(m.points, dtype=float) @ R.T + t).tolist()
    if m.normals:
        out.normals = (np.asarray(m.normals, dtype=float) @ R.T).tolist()
    out.faces = m.faces
    out.mesh_seconds = 0.0
    return out
