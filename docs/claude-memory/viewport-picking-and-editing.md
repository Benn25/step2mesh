---
name: viewport-picking-and-editing
description: Why VTK observers cannot pick clicks, and how assembly-tree editing preserves geometry
metadata:
  type: project
---

**Picking must be filtered at the QT level, never through VTK observers.**
`vtkInteractorStyleTrackballCamera` calls `GrabFocus()` on button-down, after
which VTK routes events only to the style: a `LeftButtonReleaseEvent` observer
NEVER fires (verified - the press observer fires, the release one does not).
Clicking therefore silently did nothing. `Viewport.enable_picking` now installs
a Qt `eventFilter` on the interactor widget and handles Press/Move/Release/
DblClick itself, returning False so the trackball still gets its drag. Convert
coordinates with `y = height - 1 - qt_y` and multiply by `devicePixelRatioF()`.
A release more than DRAG_SLOP (4 px) from the press is an orbit, not a click, so
the selection survives. Clicking empty space picks None = deselect all.

**Assembly-tree editing** (`stepusd/gui/treeedit.py`): every node's matrix is
LOCAL to its parent, so reparenting must rewrite it as
`inverse(new_parent_world) * node_world` or the part jumps across the model.
Deleting a component lifts its children with the same correction. Reparenting a
node into its own descendant is refused (it would detach the branch). Verified:
world positions bit-identical before and after create / delete / reparent.
`AssemblyTree.dropEvent` reports the drop and does NOT let Qt move the rows -
the widget is rebuilt from the Node tree after every edit, so a Qt move would
double it.

**Quad pairing must happen AFTER the global weld.** Pairing per-face beforehand
looks fine but welding can merge two corners of an already-formed quad into a
zero-area bowtie, which reads as one non-manifold edge plus two winding errors
(3 of 243 bodies, only at certain deflections). `_pair_planar_quads` now runs on
final welded indices and rejects any quad without 4 distinct vertices.

See [[quads-and-colour-modes]] and [[mesh-repair-and-names]].
