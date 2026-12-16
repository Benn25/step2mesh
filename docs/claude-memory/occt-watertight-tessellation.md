---
name: occt-watertight-tessellation
description: How to get watertight, sharp-shaded meshes out of OCCT tessellation, plus the stale-triangulation trap
metadata:
  type: project
---

Benn's hard requirement: a CAD solid must NEVER export as a non-watertight mesh
(Fusion 360 unwelds at material boundaries and sharp angles - he considers this
disqualifying). Verified achievable on 2026-08-28 with OCCT 7.9.3:

- Merge ALL faces of a solid into ONE vertex pool, but weld in a RESTRICTED way:
  positional (exact-coordinate) welding is scoped to a SINGLE face - that is what
  closes seams and poles - while welding ACROSS faces is done TOPOLOGICALLY, via
  `BRep_Tool.PolygonOnTriangulation` node correspondence along each shared edge.
  Global positional welding is wrong: on real translated CAD, adjacent surfaces
  do not meet exactly (measured ~0.07-0.13 mm apart on a SolidWorks file), and
  fusing by proximity would also weld unrelated faces on sub-deflection features.
  The topological correspondence is exact and needs no tolerance - verified all
  919 shared edges on a real part had matching polygon node counts.
- Degenerate edges (poles/apexes) have ONE adjacent face, so the pairwise rule
  never sees them: union all nodes of their polygon explicitly.
- Remove zero-volume FLAPS: two triangles on the same 3 vertices with opposite
  winding, produced where a sliver face is thinner than the deflection. They make
  edges non-manifold (used 4x). Dropping both members restores manifoldness and
  changes neither volume nor silhouette (measured areas ~0.0002-0.001 mm^2).
- Report `boundary_edges` (actual HOLES) separately from `nonmanifold_edges`
  (>2 triangles) - they are different problems and Benn only ever cared about holes.
- Get sharpness from `normals` at **faceVarying** interpolation (one normal per
  face-corner), NOT by splitting vertices. Blender imports these as custom split
  normals and derives sharp edges itself.
- Use `GeomLProp`/`BRepLProp_SLProps` at each node's UV for exact surface normals;
  negate them and flip winding when the face is `TopAbs_REVERSED`.
- Drop degenerate triangles (seam/pole collapse) before emitting.
- Validate: every undirected edge used exactly twice AND every directed edge exactly
  once. Verified watertight on sphere poles, cone apex, torus double seam, genus-1
  and genus-4 solids.

TRAP: `BRepMesh_IncrementalMesh` silently ignores a request for a COARSER mesh if the
shape already carries a finer triangulation. A deflection slider would appear dead when
dragged toward coarse. Fix with `BRepTools.Clean_s(shape)` before remeshing, or set
`IMeshTools_Parameters.AllowQualityDecrease = True`. Both work identically.

Note: at loose deflection the ANGULAR limit becomes the binding constraint, so triangle
count stops falling - that is correct behaviour, not the trap above.
See [[blender-usd-import-instancing]] and [[step-fbx-converter-env]].
