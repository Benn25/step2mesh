---
name: structured-tessellation
description: Axis-aligned ruled grids on cylinders/cones - what OCCT already does, what it doesn't, and the rule that keeps it watertight
metadata:
  type: project
---

Benn asked (2026-08-28) for cylindrical/conical faces to be tessellated with
edges running ALONG THE AXIS, "like Fusion 360", instead of OCCT's
"anarchical mess". Measured findings, in order of usefulness:

**OCCT already does this for simple bands.** A cylindrical face whose UV domain
is a rectangle with all nodes on the two v-rings gets a ladder triangulation
from OCCT anyway - before/after renders were pixel-identical. Do not promise
Benn a visual win on those; show him a comparison instead.

**The measurable defect is ELONGATION, not disorder.** On his real assembly,
cylinder triangles were 42% slivers (aspect ratio > 20), 95th percentile AR 140,
because a long bore gets only two rings joined by ribbon triangles. The fix is
to subdivide along the axis, i.e. exactly the "max aspect ratio" control he
mentioned earlier as a nice-to-have. `MeshParams.grid_aspect` (GUI: "Max cell
aspect", CLI: `--grid-aspect`, default 8) drives it; `structured=False` /
`--no-grid` disables the whole thing.

**HARD RULE: only subdivide a FULL REVOLUTION.** On a partial arc the u=umin and
u=umax lines are real boundary edges shared with neighbouring faces; inserting
row vertices there creates T-junctions the neighbour lacks and tears the mesh -
measured 26-44 leaking bodies before the guard `(umax-umin) >= 2*pi - 1e-6`.
On a closed face those lines are the seam, internal to the face, so extra points
are harmless. Also route new interior points through the SAME per-face weld map
as boundary nodes, or the seam splits open (u=umin and u=umax are one 3D point).

**Where the remaining visual mess actually lives:** planes 35% slivers, torus
34%, bspline 11% - NOT cylinders once gridded. The sunburst look on circular
flanges is planar faces with circular boundaries, which would need interior
point insertion plus a constrained Delaunay. Not done yet.

Note when validating: `BRepGProp.VolumeProperties_s(shape, props)` with default
args is INACCURATE (was off by 20% on one body); pass `(shape, props, 1e-6, True)`
before concluding a mesh is wrong. See [[occt-watertight-tessellation]].

**UPDATE 2026-08-29: the iso-line lattice now ships ON.** `_lattice_remesh`
re-meshes trimmed cylinders/cones on rails at the boundary's own u values
(Delaunay + constrained-edge recovery). It is safe only because of FOUR guards,
all of which must survive any edit: patch soundness in UV; the same check
re-run on WELDED indices (a seam face is sound in UV and degenerate in space);
rejection of faces whose boundary refs weld onto themselves; and a body-level
re-mesh without the lattice if the body still is not sealed. That last one turns
an open-ended correctness risk into a bounded cost - use the same discipline for
anything similar rather than chasing failure modes one at a time.

Gains: 62-67% of trimmed faces take the lattice; valve cones 45.8% -> 53.4%,
handle cones 80.1% -> 85.3%, cylinders unchanged, quads +26%. The rejected third
is mostly "recovery failed" (crossing edges exist but none flippable).
`LATTICE_STATS` counts every exit reason.

Sweep BOTH deflection and angle when testing: a lattice bug passed every
deflection at angle 20 and failed at angle 18.
