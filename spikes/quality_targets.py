"""A quality change must reach the SELECTED part and nothing else.

Benn, on a client gearbox: "I was changing the tesselation quality of one
selected part, and I saw that it changed also the quality of another non
selected part." Two causes, both asserted here:

  1. any hidden body (H, or the work set's ignored parts) was read as
     "isolated", which makes the panel drive EVERY visible part;
  2. paths were bare names, and CATIA names placed parts by part TYPE, so
     different parts under one parent shared a key ("RING-O" x5).

    python spikes/quality_targets.py [cache_dir]     (default: the handle)

Copies of the SAME part definition share one mesh by design (instancing), so
they legitimately change together; the assertions allow exactly those.
"""
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "spikes"))
os.chdir(ROOT)


def main():
    from collections import defaultdict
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

    def wait_tess(timeout=400):
        end = time.time() + timeout
        while time.time() < end:
            app.processEvents(QEventLoop.AllEvents, 20)
            if w.meshes and w._worker is None and not w._pending:
                pump(0.3)
                return True
            time.sleep(0.01)
        return False

    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    w = MainWindow()
    w.resize(1400, 900)
    place(w)
    w.show()
    w.viewport.start()
    pump(0.5)
    w._loaded(load_cache(cache))
    assert wait_tess(), "first tessellation timed out"
    w.c_live.setChecked(False)          # change the targets, do not re-mesh

    occs = w.occurrences
    check(len({o.path for o in occs}) == len(occs),
          f"every placed part has its own path ({len(occs)})")
    want_rows = sum(len(w.doc.protos[o.proto_key].bodies) for o in occs)
    check(len(w._body_items) == want_rows,
          f"one outliner row per placed body ({len(w._body_items)} of {want_rows})")

    def tune(key):
        """Select ONE body, move the deviation as a user would, return the
        (part, body) pairs whose quality changed."""
        w._custom.clear()
        w._quality.clear()
        w._select_keys({key})
        w.s_defl.set_value(w.s_defl.value() * 0.7)
        w._param_changed()
        return set(w._custom)

    def expected(key):
        occ = w._occ_by_path[key[0]]
        return {(occ.proto_key, key[1])}

    # a body to tune, and one to hide that is a DIFFERENT part
    keys = sorted(w._body_items)
    a = keys[len(keys) // 2]
    other = next(k for k in keys
                 if w._occ_by_path[k[0]].proto_key != w._occ_by_path[a[0]].proto_key)

    got = tune(a)
    check(got == expected(a), f"nothing hidden: only the selected part changes ({len(got)})")

    w._select_keys({other})
    w._hide_selection()
    pump(0.2)
    got = tune(a)
    check(got == expected(a),
          f"one part hidden with H: still only the selected part ({len(got)} changed)")
    w._set_all_visible(True)

    w._select_keys({a})
    w._ignore_unselected()
    pump(0.2)
    got = tune(a)
    check(got == expected(a),
          f"everything else ignored: still only the selected part ({len(got)} changed)")
    w._restore_ignored()
    wait_tess()
    w.c_live.setChecked(False)

    # different parts that share a display name under one parent
    by_name = defaultdict(set)
    for o in occs:
        parent = o.path.rsplit("/", 1)[0] if "/" in o.path else ""
        by_name[(parent, o.name)].add(o.proto_key)
    clashes = [k for k, v in by_name.items() if len(v) > 1]
    print(f"  {len(clashes)} names shared by DIFFERENT parts in this model")
    for parent, name in clashes:
        twins = [o for o in occs if o.name == name
                 and (o.path.rsplit("/", 1)[0] if "/" in o.path else "") == parent]
        first = twins[0]
        got = tune((first.path, 0))
        leaked = {pk for pk, _ in got} - {first.proto_key}
        check(not leaked, f"'{name}': tuning {first.path.rsplit('/', 1)[-1]} "
              f"leaves the other {len(twins) - 1} same-named part(s) alone")

    w.close()
    print("\nPASSED" if not fails else f"\nFAILED ({len(fails)}): {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":      # the pool re-imports this module on Windows
    main()
