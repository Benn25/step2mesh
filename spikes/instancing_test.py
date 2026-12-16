"""Instancing end to end on the SKF model (no GUI).

    python spikes/instancing_test.py

1. groups every set of identical bodies (exact volume + face count), the
   first of each as master, and matches the rest onto it;
2. meshes ONLY the masters and derives every instance from its master;
3. writes USD with the groups, reads it back, and checks that every instanced
   body's world-space mesh lies ON ITS OWN B-rep (exact distance), that it is
   typed Mesh through its reference, and that each group is one definition.
Also reports the meshing time saved, and that every derived mesh is sealed.
"""
import collections
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.chdir(ROOT)


def main():
    import numpy as np
    from pxr import Usd, UsdGeom
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    from OCP.TopExp import TopExp
    from OCP.TopAbs import TopAbs_ShapeEnum
    from OCP.TopTools import TopTools_IndexedMapOfShape
    from stepusd.loadproc import load_cache
    from stepusd import instancing as I
    from stepusd.tessellate import tessellate, MeshParams
    from stepusd.writer import write_usd
    from stepusd.scene import flatten

    fails = []

    def check(cond, msg):
        print(("  ok    " if cond else "  FAIL  ") + msg)
        if not cond:
            fails.append(msg)

    cache = next(c for c in (os.path.join(ROOT, ".cache", d) for d in os.listdir(".cache"))
                 if os.path.exists(os.path.join(c, "scene.json"))
                 and "SKF-200S" in open(os.path.join(c, "scene.json"), encoding="utf-8").read()[-400:])
    doc = load_cache(cache)

    fp = collections.defaultdict(list)
    for k, p in doc.protos.items():
        for i, b in enumerate(p.bodies):
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(b, g)
            m = TopTools_IndexedMapOfShape()
            TopExp.MapShapes_s(b, TopAbs_ShapeEnum.TopAbs_FACE, m)
            fp[(round(g.Mass(), 1), m.Extent())].append((k, i))
    groups = [v for v in fp.values() if len(v) > 1]

    t0 = time.perf_counter()
    info = {d: I.analyse(doc.protos[d[0]].bodies[d[1]]) for g in groups for d in g}
    inst, igroups = {}, {}
    for gid, g in enumerate(groups):
        master = g[0]
        frames = {master: info[master].frame}
        inst[master] = (gid, np.eye(4))
        for d in g[1:]:
            r = I.match(info[master], info[d])
            if r is not None:
                inst[d] = (gid, r.T)
                frames[d] = r.frame
        igroups[gid] = {"name": f"{doc.protos[master[0]].name}_b{master[1] + 1}",
                        "master": master, "frames": frames}
    t_match = time.perf_counter() - t0
    members = {d: (igroups[g]["master"], T) for d, (g, T) in inst.items()
               if d != igroups[g]["master"]}
    print(f"{len(groups)} groups, {len(members)} instances matched in {t_match:.1f} s")
    check(len(members) == sum(len(g) - 1 for g in groups), "every duplicate matched its master")

    P = MeshParams(deflection=0.15, angle_deg=30, min_size=0.25)
    t0 = time.perf_counter()
    meshes = {}
    for k, p in doc.protos.items():
        for i, b in enumerate(p.bodies):
            if (k, i) not in members:
                meshes[(k, i)] = tessellate(b, P)
    t_masters = time.perf_counter() - t0
    for d, (m, T) in members.items():
        meshes[d] = I.transform_mesh(meshes[m], T)
    t0 = time.perf_counter()
    for d in members:
        tessellate(doc.protos[d[0]].bodies[d[1]], P)
    t_saved = time.perf_counter() - t0
    print(f"meshing: {t_masters:.1f} s with instancing; the {len(members)} instances "
          f"would have cost {t_saved:.1f} s more on their own")
    check(all(meshes[d].watertight == meshes[m].watertight for d, (m, _T) in members.items()),
          "every instance is exactly as sealed as its master")

    for k, p in doc.protos.items():
        p.meshes = [meshes[(k, i)] for i in range(len(p.bodies))]
    out = os.path.join(ROOT, "spikes", "out", "instancing.usda")
    write_usd(doc, out, instance_groups=igroups)

    st = Usd.Stage.Open(out)
    cache_x = UsdGeom.XformCache()
    occ = {o.proto_key: o for o in flatten(doc)}      # each part placed once
    worst, n_checked, typed = 0.0, 0, 0
    defs_seen = set()
    rows = []
    axis_err = []
    for prim in st.Traverse():
        if not prim.IsA(UsdGeom.Mesh) or str(prim.GetPath()).startswith("/_"):
            continue
        refs = [spec.referenceList.prependedItems for spec in prim.GetPrimStack()]
        refs = [r for lst in refs for r in lst]
        if not refs:
            continue
        typed += 1
        defs_seen.add(str(refs[0].primPath))
        # which body is this? parent Xform's referenced proto + "Body_i"
        parent = prim.GetParent()
        bi = int(prim.GetName().split("_")[-1]) - 1 if "_" in prim.GetName() else 0
        pk = next(k for k, o in occ.items() if parent.GetName() in (doc.protos[k].name, o.name)
                  or parent.GetName().startswith(doc.protos[k].name.replace(" ", "_")))
        M = np.array(cache_x.GetLocalToWorldTransform(prim)).T     # column form
        pts = np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=float)
        world = pts @ M[:3, :3].T + M[:3, 3]                      # metres
        # this body's own B-rep, placed: points from STEP are mm, occurrence world
        from stepusd.scene import to_matrix16
        W = np.array(to_matrix16(occ[pk].world)).reshape(4, 4)
        Winv = np.linalg.inv(W)
        local_mm = (world * 1000.0) @ Winv[:3, :3].T + Winv[:3, 3]
        sample = local_mm[:: max(1, len(local_mm) // 40)]
        d = I._brep_dist(sample, doc.protos[pk].bodies[bi])
        worst = max(worst, float(d.max()))
        n_checked += 1
        # the object's ORIGIN and local Z, in this body's own part frame
        o_mm = (M[:3, 3] * 1000.0) @ Winv[:3, :3].T + Winv[:3, 3]
        z = Winv[:3, :3] @ M[:3, 2]
        z /= np.linalg.norm(z)
        ax = info[(pk, bi)].axis if (pk, bi) in info else None
        if ax is not None:
            p0, u, _ = ax
            off = np.linalg.norm(np.cross(o_mm - p0, u))
            axis_err.append((off, 1 - abs(float(z @ u)), doc.protos[pk].name, bi))
        rows.append((float(d.max()), pk, bi, (pk, bi) in members))
    rows.sort(reverse=True)
    for r in rows[:6]:
        dd = r[1:3]
        rr = None
        if r[3]:
            m, _T = members[dd]
            rr = I.match(info[m], info[dd])
        print(f"   {r[0]:.4f} mm  {doc.protos[r[1]].name}#{r[2]}  "
              f"{'instance' if r[3] else 'MASTER'}  diag {info[dd].diag:.0f} mm"
              + (f"  exact={rr.exact}" if rr else ""))
    worst_off = max(a[0] for a in axis_err)
    worst_ang = max(a[1] for a in axis_err)
    check(worst_off < 1e-6 and worst_ang < 1e-9,
          f"{len(axis_err)} bodies with a rotation axis: origin ON the exact axis "
          f"(worst {worst_off:.1e} mm) and local Z along it (1-cos {worst_ang:.1e})")
    print(f"  {typed} instanced bodies in the USD, {len(defs_seen)} shared definitions")
    check(typed == len(members) + len(groups), "every grouped body is a reference, typed Mesh")
    check(len(defs_seen) == len(groups), "one definition per group")
    check(worst < 0.2, f"every instance lies on its OWN B-rep: worst {worst:.4f} mm "
                       f"({n_checked} bodies checked, exact distance)")

    # ---- Blender: origins on the axis, one shareable geometry per group ----
    import glob, json, subprocess
    bdir = r"C:\no install prog\blender\stable"
    bl = (sorted(glob.glob(bdir + r"\blender-*-lts*\blender.exe"))[-1:]
          or sorted(glob.glob(bdir + r"\blender-*\blender.exe"))[-1:])
    if not bl:
        print("  (no Blender found; skipping the Blender half)")
    else:
        rep = os.path.join(ROOT, "spikes", "out", "instancing_blender.json")
        if os.path.exists(rep):
            os.remove(rep)
        subprocess.run([bl[0], "-b", "--factory-startup", "--python",
                        os.path.join(ROOT, "spikes", "blender_instances.py"), "--", out, rep],
                       capture_output=True, timeout=900)
        r = json.load(open(rep))
        print(f"  Blender {os.path.basename(os.path.dirname(bl[0]))}: {r['meshes']} meshes, "
              f"{r['instanced']} instanced in {r['groups']} groups; datablocks "
              f"{r['datablocks_before']} -> {r['datablocks_after']} after relinking")
        check(r["off_scale"] == 0, "every object at scale 1")
        check(r["worst_local_diff"] < 1e-5, "every copy has the master's local geometry "
                                           f"(worst {r['worst_local_diff']:.1e} of size)")
        check(r["worst_world_move"] < 1e-6, "sharing one mesh per group moves nothing "
                                            f"(worst {r['worst_world_move']:.1e} m)")
        check(r["datablocks_after"] == r["datablocks_before"] - (r["instanced"] - r["groups"]),
              "relinked: one mesh datablock per group")
    print("\nPASSED" if not fails else f"\nFAILED ({len(fails)}): {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
