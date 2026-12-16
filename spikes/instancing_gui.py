"""Instancing in the app, on the SKF model.

    python spikes/instancing_gui.py

Selects a group of identical bodies, makes them instances (the ACTIVE body is
the master) and checks: the outliner heads-up, that only the master is meshed
and every copy is the master's mesh moved into place, Shift+L, that a quality
change on ANY copy lands on the group, the export, and "Remove instancing".
"""
import collections
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "spikes"))
os.chdir(ROOT)


def main():
    import numpy as np
    from PySide6.QtCore import QEventLoop
    from PySide6.QtWidgets import QApplication, QFileDialog, QMessageBox
    from pxr import Usd, UsdGeom
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    from stepusd.gui.main import MainWindow
    from stepusd.loadproc import load_cache
    from stepusd import instancing as I
    from _screen import place

    fails = []

    def check(cond, msg):
        print(("  ok    " if cond else "  FAIL  ") + msg)
        if not cond:
            fails.append(msg)

    def pump(s):
        end = time.time() + s
        while time.time() < end:
            app.processEvents(QEventLoop.AllEvents, 20)
            time.sleep(0.005)

    def wait_tess(timeout=900):
        end = time.time() + timeout
        while time.time() < end:
            app.processEvents(QEventLoop.AllEvents, 20)
            if w.meshes and w._worker is None and not w._pending:
                pump(0.3)
                return True
            time.sleep(0.01)
        return False

    QMessageBox.information = staticmethod(lambda *a, **k: None)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    w = MainWindow()
    w.resize(1500, 900)
    place(w)
    w.show()
    w.viewport.start()
    pump(0.5)
    cache = next(c for c in (os.path.join(ROOT, ".cache", d) for d in os.listdir(".cache"))
                 if os.path.exists(os.path.join(c, "scene.json"))
                 and "SKF-200S" in open(os.path.join(c, "scene.json"), encoding="utf-8").read()[-400:])
    w._loaded(load_cache(cache))
    assert wait_tess(), "first tessellation timed out"

    # the biggest set of identical bodies, by exact volume
    fp = collections.defaultdict(list)
    for (path, bi) in w._body_items:
        occ = w._occ_by_path[path]
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(w.doc.protos[occ.proto_key].bodies[bi], g)
        fp[round(g.Mass(), 1)].append((path, bi))
    group = max(fp.values(), key=len)
    print(f"  test group: {len(group)} identical bodies")
    act = group[3]
    w._select_keys(set(group), active=act)
    w._make_instances()
    pump(0.2)
    assert wait_tess(), "re-mesh timed out"
    adef = (w._occ_by_path[act[0]].proto_key, act[1])
    defs = {(w._occ_by_path[p].proto_key, b) for p, b in group}
    check(set(w._inst) == defs, f"all {len(defs)} bodies are in one instance group")
    check(len(w._inst_groups) == 1 and w._inst_groups[next(iter(w._inst_groups))]["master"] == adef,
          "the ACTIVE body is the master")

    # only the master was meshed; every copy is the master's mesh, moved
    mm = w._mesh_of(*adef)
    ok_moved, ok_free = True, True
    for d in defs - {adef}:
        m = w._mesh_of(*d)
        T = w._inst[d][1]
        want = np.asarray(mm.points) @ T[:3, :3].T + T[:3, 3]
        ok_moved &= np.allclose(np.asarray(m.points), want, atol=1e-9)
        ok_free &= m.mesh_seconds == 0.0
    check(ok_moved, "every copy is exactly the master's mesh moved into place")
    check(ok_free, "and none of them was meshed (0 ms each)")
    labels = {w._body_items[k].text(1) for k in group}
    check(labels == {f"inst×{len(group)}"}, f"outliner shows {labels}")

    # Shift+L from ONE body selects the whole group
    w._select_keys({group[0]})
    w._select_instances()
    check(w._selected_keys() == set(group), "Shift+L selects every instance")

    # a quality change on ANY copy lands on the group's master
    w._custom.clear()
    w._quality.clear()
    w.c_live.setChecked(False)
    w._select_keys({group[-1]})
    w.s_defl.set_value(w.s_defl.value() * 0.7)
    w._param_changed()
    check(set(w._custom) == {adef}, "a quality edit on a copy is stored on the master")
    w._retessellate()
    assert wait_tess(), "re-mesh timed out"
    m0 = w._mesh_of(*adef)
    check(all(len(w._mesh_of(*d).faces) == len(m0.faces) for d in defs),
          "and every copy follows it")

    # export: the group is ONE definition, every copy references it
    out = os.path.join(ROOT, "spikes", "out", "instancing_gui.usda")
    QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (out, ""))
    w.export_usd()
    st = Usd.Stage.Open(out)
    refs = set()
    n = 0
    for prim in st.Traverse():
        if prim.IsA(UsdGeom.Mesh) and not str(prim.GetPath()).startswith("/_"):
            items = [r for spec in prim.GetPrimStack() for r in spec.referenceList.prependedItems]
            if items:
                n += 1
                refs.add(str(items[0].primPath))
    check(n == len(group) and len(refs) == 1,
          f"export: {n} copies reference {len(refs)} shared definition")

    # remove instancing: back to meshing each body itself
    w._select_keys(set(group))
    w._dissolve_instances()
    assert wait_tess(), "re-mesh timed out"
    check(not w._inst and all(w._mesh_of(*d).mesh_seconds > 0 for d in defs),
          "Remove instancing: every body is meshed on its own again")

    w.close()
    print("\nPASSED" if not fails else f"\nFAILED ({len(fails)}): {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":      # the pool re-imports this module on Windows
    main()
