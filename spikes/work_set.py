"""Work set: select what is visible from outside, ignore the rest.

Asserts, on the handle (real hierarchy, instancing):
  - "Select visible from outside" selects some bodies, not all of them;
  - "Ignore unselected" hides the rest, unlists them, and Alt+H / Show all
    does NOT bring them back;
  - a re-mesh does not send ignored bodies to the mesher;
  - Export USD leaves them out by default, and writes them with the
    "Include ignored parts in export" box ticked;
  - "Restore ignored" brings everything back.
"""
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "spikes"))
os.chdir(ROOT)

from PySide6.QtCore import QEventLoop
from PySide6.QtWidgets import QApplication, QFileDialog, QMessageBox
from pxr import Usd, UsdGeom

from stepusd.gui.main import MainWindow
from stepusd.loadproc import load_cache
from _screen import place

OUT = os.path.join(ROOT, "spikes", "out")
fails = []


def check(cond, msg):
    print(("  ok    " if cond else "  FAIL  ") + msg)
    if not cond:
        fails.append(msg)


def pump(app, s):
    end = time.time() + s
    while time.time() < end:
        app.processEvents(QEventLoop.AllEvents, 20)
        time.sleep(0.005)


def wait_tess(app, w, timeout=300):
    end = time.time() + timeout
    while time.time() < end:
        app.processEvents(QEventLoop.AllEvents, 20)
        if w.meshes and w._worker is None and not w._pending:
            pump(app, 0.3)
            return True
        time.sleep(0.01)
    return False


def meshes_in(path):
    st = Usd.Stage.Open(path)
    return sum(1 for p in st.Traverse()
               if p.IsA(UsdGeom.Mesh) and not str(p.GetPath()).startswith("/_"))


def main():
    # dialogs answer themselves
    QMessageBox.information = staticmethod(lambda *a, **k: None)
    QMessageBox.warning = staticmethod(lambda *a, **k: None)

    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    w = MainWindow()
    w.resize(1400, 900)
    place(w)
    w.show()
    w.viewport.start()
    pump(app, 0.5)

    w._loaded(load_cache(os.path.join(ROOT, ".cache", "handle")))
    assert wait_tess(app, w), "first tessellation timed out"
    total = len(w._body_items)
    print(f"handle: {total} body rows")

    # --- detection ---------------------------------------------------------------
    w._select_visible()
    pump(app, 0.3)
    vis = w._selected_keys()
    check(0 < len(vis) < total, f"visible from outside: {len(vis)} of {total} bodies")

    # --- ignore the rest -----------------------------------------------------------
    w._ignore_unselected()
    pump(app, 0.3)
    ign = set(w._ignored)
    check(ign == set(w._body_items) - vis, f"{len(ign)} bodies ignored = the unselected ones")
    check(ign <= w.viewport._hidden, "every ignored body is hidden in the viewport")
    check(all(w._body_items[k].isHidden() for k in ign), "every ignored row is unlisted")
    w._set_all_visible(True)            # what Alt+H and "Show all" do
    pump(app, 0.3)
    check(ign <= w.viewport._hidden, "Alt+H / Show all does NOT bring ignored bodies back")

    # --- re-mesh skips them --------------------------------------------------------
    skip = w._ignored_bodies()
    check(len(skip) > 0, f"{len(skip)} (part, body) pairs never sent to the mesher")
    before = {k: list(ms) for k, ms in w.meshes.items()}
    w.s_defl.set_value(w.s_defl.value() * 0.8)
    w._retessellate()
    assert wait_tess(app, w), "re-mesh timed out"
    kept = all(w.meshes[pk][bi] is before[pk][bi] for pk, bi in skip)
    check(kept, "ignored bodies kept their old mesh object (not re-meshed)")

    # --- export --------------------------------------------------------------------
    p1 = os.path.join(OUT, "workset_default.usda")
    p2 = os.path.join(OUT, "workset_with_ignored.usda")
    QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (p1, ""))
    w.export_usd()
    QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (p2, ""))
    w.a_export_ignored.setChecked(True)
    w.export_usd()
    w.a_export_ignored.setChecked(False)
    n1, n2 = meshes_in(p1), meshes_in(p2)
    print(f"  export: {n1} meshes by default, {n2} with ignored included")
    check(n1 < n2, "Export USD leaves ignored parts out by default")
    check(n2 == sum(len(w.doc.protos[o.proto_key].bodies) for o in w.occurrences),
          "ticking 'Include ignored parts' writes every placed body")

    # --- restore -------------------------------------------------------------------
    w._restore_ignored()
    pump(app, 0.3)
    check(not w._ignored and not w.viewport._hidden, "Restore ignored brings everything back")
    check(not any(it.isHidden() for it in w._body_items.values()), "every row listed again")
    wait_tess(app, w)

    w.close()
    print("\nPASSED" if not fails else f"\nFAILED ({len(fails)}): {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":     # the pool re-imports this module on Windows
    main()
