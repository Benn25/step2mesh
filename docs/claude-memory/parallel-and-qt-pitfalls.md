---
name: parallel-and-qt-pitfalls
description: Multi-core tessellation via processes, and the Qt drag-drop crash
metadata:
  type: project
---

**Multi-core tessellation** (`stepusd/parallel.py`). Threads cannot help: OCP
holds the GIL through BRepMesh. Processes can, but TopoDS_Shape is not
picklable, so each worker re-reads `shapes.brep` from the loader cache once
(`init_worker`) and is then addressed by (prototype index, body index).
Measured on the 243-body handle: 15.4 s sequential -> 3.8 s on 8 workers (4.0x),
byte-identical meshes, zero leaks. In the GUI the first tessellation went ~15 s
-> 5.0 s and warm slider drags land at 3.7-4.1 s.
- Keep the pool WARM on MainWindow (`_ensure_pool`): each worker pays ~0.5 s to
  read the BRep, so recreating it per drag would undo the win.
- Set `MeshParams.parallel=False` inside workers, or OCCT's own TBB threads
  oversubscribe against the process pool.
- Any test that creates a pool needs `if __name__ == "__main__":` -- Windows
  spawn re-imports the main module and will otherwise fork-bomb itself.
- GPU is not an option: OCCT's mesher is sequential B-rep work with
  data-dependent branching. Cores are the win. Say so plainly if asked again.

**Qt drag-drop crash.** Handling a drop by rebuilding the tree INSIDE
`dropEvent` destroys the QTreeWidgetItems Qt is still using for the drag, and
PySide6 reports it as `AttributeError: Slot 'MainWindow::_selection_changed()'
not found` -- which points nowhere near the real cause. Fix in
`AssemblyTree.dropEvent`: resolve items to Nodes while they are still alive,
`ev.accept()`, then `QTimer.singleShot(0, ...)` to emit. The `dropped` signal
now carries Nodes, never items.

**Quality presets** (`stepusd/gui/presets.py`) hold ABSOLUTE deflection/angle,
not multipliers -- "Fine = 0.05 mm / 10 deg" is reasonable about, "0.35x the
global" is not. Saved to quality_presets.json beside the project.
See [[per-part-quality-and-bsplines]] and [[viewport-picking-and-editing]].

**Never put a Python object into QTreeWidgetItem data if the tree allows drags.**
Qt serialises item data into MIME for an InternalMove, and PySide6 pickles it:
storing a Node (which holds a gp_Trsf) made every drag die with
`TypeError: cannot pickle 'OCP.OCP.gp.gp_Trsf' object`. Store an int id and keep
`{id: Node}` on the window; `AssemblyTree.node_resolver` maps back.

**Quality is keyed per BODY, not per part.** Benn's valve is ONE prototype with
164 bodies, so a part-level key applied every change to all 164 at once (it only
looked correct on the handle, where parts have one body each). `params_for` now
takes (proto, body_index) and the mesh cache key is (proto key, body index,
signature).

**Hide state must be keyed on the Node, not the path.** Paths are built from
names, so a rename or reparent renumbers every path-based key and hidden bodies
would silently reappear on the next rebuild. `_hidden_nodes` holds
{(id(node), body index)} and `_populate_tree` restores check states from it.

Worker cap raised to min(16, cpu-1); on a 32-core machine the valve now loads and
tessellates in 4.1 s and warm slider drags on the handle land at 3.2-3.6 s.
