---
name: benn-real-step-files
description: What Benn's real SolidWorks STEP exports actually contain, and why hierarchy/instancing is missing
metadata:
  type: project
---

Benn's representative file (2026-08-28) is
`8-7 DBXA-80S1A-JIS5K（／1R分岐）.STEP`, 32 MB, from **SolidWorks 2026** via
SwSTEP 2.0, in Benn's own words "a typical kind of assembly I use for my
projects". Analysed contents:

- `FILE_SCHEMA = CONFIG_CONTROL_DESIGN` (AP203)
- **1** PRODUCT_DEFINITION, **0** NEXT_ASSEMBLY_USAGE_OCCURRENCE -> the export is
  FLATTENED. There is no assembly tree and no instancing to preserve, so the
  hierarchy and instance-colour features have nothing to work with on this file.
- **0** MANIFOLD_SOLID_BREP; the 161 CLOSED_SHELLs hang off a single
  SHELL_BASED_SURFACE_MODEL -> exported as a SURFACE model, so OCCT yields
  TopoDS_Shell not TopoDS_Solid. We promote closed shells to solids (see
  [[occt-watertight-tessellation]]); 161 promote, 3 are genuinely OPEN_SHELL.
- Surfaces are all analytic (planes, cylinders, cones, tori, spheres), no
  B-splines. 3911 faces, 200k points.

So to get the assembly hierarchy + instancing he actually wants, Benn must change
his SolidWorks STEP export settings: choose AP214/AP242 rather than AP203, and
export solid rather than surface geometry. Worth re-checking any new sample file
for NEXT_ASSEMBLY_USAGE_OCCURRENCE before assuming the converter lost structure.

Timing on this file: 36 s to parse (subprocess), 0.8 s from cache, ~7 s to
tessellate all 164 bodies at 0.33 mm (345k triangles), ~10 s at 0.05 mm (742k).
