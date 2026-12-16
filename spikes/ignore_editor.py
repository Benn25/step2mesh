"""The Time column, "Ignore selected", and the ignored-set editor.

    python spikes/ignore_editor.py [cache_dir]      (default: the handle)

Asserts:
  - every outliner row carries a mesh time in Benn's format, coloured;
  - "Ignore selected" ignores exactly the selection;
  - edit mode splits the 3D view and the outliner, the ignored side shows
    exactly the ignored set, and leaving it puts everything back;
  - ghosts show the OTHER side faintly and are not pickable;
  - "Sync cameras" shares one camera, unticked they move independently;
  - a click on the ignored side selects there, and "Restore selected" moves
    exactly that body back.
Also measures what the ghosts cost in render time, and saves a screenshot.
"""
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "spikes"))
os.chdir(ROOT)

TIME_RE = re.compile(r"^(<1ms|[1-9]\d{0,2}ms|0ms|\d\.\d\ds|\d\d\.\ds|\d{3}s|"
                     r"\d\.\d\dmin|\d\d\.\dmin|\d{3}min)$")


def main():
    from PySide6.QtCore import QEventLoop
    from PySide6.QtWidgets import QApplication
    from stepusd.gui.main import MainWindow
    from stepusd.loadproc import load_cache
    from _screen import place

    cache = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, ".cache", "handle")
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

    def wait_tess(timeout=600):
        end = time.time() + timeout
        while time.time() < end:
            app.processEvents(QEventLoop.AllEvents, 20)
            if w.meshes and w._worker is None and not w._pending:
                pump(0.3)
                return True
            time.sleep(0.01)
        return False

    def render_ms(vp, n=8):
        rw = vp.interactor.GetRenderWindow()
        rw.Render()
        t0 = time.perf_counter()
        for _ in range(n):
            vp.renderer.GetActiveCamera().Azimuth(3)
            rw.Render()
        return (time.perf_counter() - t0) / n * 1000

    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    w = MainWindow()
    w.resize(1600, 950)
    place(w)
    w.show()
    w.viewport.start()
    w.viewport.enable_picking(w._on_pick, w._on_pick_double)
    pump(0.5)
    w._loaded(load_cache(cache))
    assert wait_tess(), "first tessellation timed out"

    # ---- Time column ------------------------------------------------------
    texts = [it.text(3) for it in w._body_items.values()]
    bad = [t for t in texts if not TIME_RE.match(t)]
    check(not bad, f"every body row shows a valid time ({len(texts)} rows; bad: {bad[:3]})")
    part_rows = [it for p, it in w._node_items.items() if it.text(3)]
    check(len(part_rows) > 0 and all(TIME_RE.match(it.text(3)) for it in part_rows),
          f"part rows show their bodies' total ({len(part_rows)} rows)")
    slow = max(w._body_items.items(),
               key=lambda kv: w._mesh_at_path(*kv[0]).mesh_seconds)
    print(f"  slowest body: {slow[1].text(0)}  {slow[1].text(3)}")

    # ---- Ignore selected ----------------------------------------------------
    keys = sorted(w._body_items)
    pick = set(keys[5:25])
    w._select_keys(pick)
    w._ignore_selected()
    pump(0.2)
    check(w._ignored == pick, f"Ignore selected ignored exactly the {len(pick)} selected bodies")
    check(pick <= w.viewport._hidden, "and the main view hides them")

    # ---- edit mode ----------------------------------------------------------
    w.c_ign_edit.setChecked(True)
    pump(0.6)
    v2 = w.viewport2
    allk = set(w._body_items)
    check(v2 is not None and w._vp_right.isVisible(), "edit mode opens the second 3D view")
    check(w.tree_ign.isVisible(), "and the second outliner")
    check(v2._hidden == allk - w._ignored, "the ignored view shows exactly the ignored set")
    n_rows = 0
    stack = [w.tree_ign.topLevelItem(i) for i in range(w.tree_ign.topLevelItemCount())]
    while stack:
        it = stack.pop()
        d = it.data(0, 0x0100)
        n_rows += 1 if d and d[0] == "body" else 0
        stack.extend(it.child(j) for j in range(it.childCount()))
    check(n_rows == len(w._ignored), f"ignored outliner lists {n_rows} bodies = the set")
    shared = v2.renderer.GetActiveCamera() is w.viewport.renderer.GetActiveCamera()
    check(shared, "Sync cameras (default): both views share one camera")

    # ghosts: cost and behaviour
    off_main, off_v2 = render_ms(w.viewport), render_ms(v2)
    w.c_ign_ghost.setChecked(True)
    pump(0.3)
    on_main, on_v2 = render_ms(w.viewport), render_ms(v2)
    print(f"  render ms per frame  main {off_main:.1f} -> {on_main:.1f} with ghosts   "
          f"ignored view {off_v2:.1f} -> {on_v2:.1f}")
    ga = [a for o, b, a in w.viewport._actors if (o.path, b) in w._ignored]
    check(all(a.GetVisibility() and not a.GetPickable()
              and abs(a.GetProperty().GetOpacity() - 0.10) < 1e-6 for a in ga),
          "ghosts: ignored parts drawn faintly in the used view, not pickable")
    g2 = [a for o, b, a in v2._actors if (o.path, b) not in w._ignored]
    check(all(not a.GetPickable() for a in g2 if a.GetVisibility()),
          "ghosts in the ignored view are not pickable either")

    shot = os.path.join(ROOT, "spikes", "out", "ignore_editor.png")
    pump(0.5)
    w.screen().grabWindow(w.winId()).save(shot)
    print(f"  screenshot: {shot}")

    # independent cameras
    w.c_ign_sync.setChecked(False)
    pump(0.2)
    c1, c2 = w.viewport.renderer.GetActiveCamera(), v2.renderer.GetActiveCamera()
    before = c2.GetPosition()
    c1.Azimuth(40)
    w.viewport.render()
    check(c1 is not c2 and c2.GetPosition() == before,
          "unticked: the ignored view's camera does not follow")
    w.c_ign_sync.setChecked(True)
    pump(0.2)

    # pick on the ignored side, restore it
    target = sorted(w._ignored)[0]
    w._on_pick_ign(target)
    check(w._ign_selected_keys() == {target}, "a click on the ignored side selects that body there")
    w._restore_selected_ignored()
    pump(0.3)
    wait_tess()
    check(target not in w._ignored and len(w._ignored) == len(pick) - 1,
          "Restore selected brings back exactly that body")
    check(target not in w.viewport._hidden and target in v2._hidden,
          "it moves from the ignored view to the used one")

    # leave edit mode
    w.c_ign_edit.setChecked(False)
    pump(0.3)
    check(not w._vp_right.isVisible() and not w.tree_ign.isVisible(),
          "leaving edit mode closes the split")
    check(not w.viewport._ghost_keys and w._ignored <= w.viewport._hidden,
          "and the main view hides the ignored parts again, no ghosts")

    w.close()
    print("\nPASSED" if not fails else f"\nFAILED ({len(fails)}): {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":      # the pool re-imports this module on Windows
    main()
