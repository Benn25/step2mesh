---
name: quads-and-colour-modes
description: Quad output on ruled grids, per-face material slots, and the two colour modes
metadata:
  type: project
---

**Quads.** `Mesh.faces` holds polygons (3 or 4 indices), not just triangles;
`Mesh.tris` and `Mesh.tri_face` remain as derived properties for code that wants
a triangulated view. In `_ladder`, when both rows advance to the SAME u the cell
is emitted as one quad whose side edges are exactly axial, instead of being split
by a diagonal. Toggle: `MeshParams.quads` / GUI "Quads where possible" /
`--no-quads`. Verified in Blender: 1680 quads + 256 tris on one mesh, 0
non-manifold, 0 loose verts. Only ruled-grid (cylinder/cone) faces make quads;
everything else stays triangles.

**Axis-aligned edges.** Two fixes mattered. `_ladder` must advance by the
PARAMETER u, not by normalised index - advancing by index makes every edge
diagonal and the cylinder appears to twist (that was Benn's complaint). And
boundary nodes must be found from the face's edge polygons EXCLUDING seams
(`BRep_Tool.IsClosed_s(edge, face)`): OCCT puts extra nodes along a cone's seam
at intermediate v, which made every cone fail the "simple band" test. Result on
his model: cylinders 76.8% -> 85.5% of triangles with an axis-parallel edge.
Cones stay ~12%: 195 of 199 are TRIMMED (boundary does not follow the iso-lines)
so no ruled grid is possible; they only get `_flip_toward_axis`, which rewires
interior diagonals without touching any vertex. Fixing those properly needs a
constrained Delaunay in UV - not done.

**Colour modes** (`stepusd/gui/palette.py`, muted//golden-ratio hues, nothing
1990s-flashy):
1. Material colours - per-FACE STEP colours. A part with several materials stays
   ONE welded mesh and gets one material slot per colour, via UsdShade materials
   + `UsdGeom.Subset` (familyName "materialBind"). Verified: 5 slots on one mesh
   in Blender with correct base colours and face assignment. GeomSubset indices
   are FACE indices, so index `m.face_source`, never the triangulated view.
2. By component - one hue per component, lightness ramp 0.40-0.70 per body inside.
3. By part - one colour per prototype, so repeated hardware matches.
Bodies that are not watertight always override the mode: amber for open shells,
red for non-manifold, so they can be spotted. They are also labelled in the tree.

NOTE: Benn's own STEP has NO colour data at all (0 STYLED_ITEM, 0 COLOUR_RGB), so
Material mode shows one grey there. Test with `spikes/make_multicolor_step.py`,
which builds a single body carrying several face colours. See
[[benn-real-step-files]] and [[structured-tessellation]].
