---
name: mesh-repair-and-names
description: OCCT meshing defects that break watertightness, and how Japanese names survive to Blender
metadata:
  type: project
---

**OCCT leaves real holes in valid closed solids.** Found on Benn's
HandleModel_ASSY (2026-08-29): 6 of 243 solids had boundary edges even though
every solid was `BRepCheck_Analyzer`-valid, every shell `Closed()`, every shared
edge welded with perfect node correspondence, and no face missing triangles. The
cause was a SLIVER FACE that BRepMesh under-meshed: 13 boundary nodes but ONE
triangle. Its unused boundary nodes still weld to the neighbours, so the
neighbours' edges end up used once. Three layers now handle this:
1. `_repair_undermeshed` - if a face's triangulation does not reach all of its
   own boundary nodes, re-triangulate from the boundary loop by ear clipping.
   Normalise UV to a unit box first (a sliver underflows every ear test), and
   orient the loop CCW in UV or every repaired triangle faces the wrong way
   (shows up as winding errors, not holes). Fan fallback when ear clipping fails.
2. `_fill_holes` - last resort, ONLY for closed solids: chain the remaining
   boundary edges into loops and cap each with a fan wound against the rim.
   Never applied to genuine open shells - the valve's 3 open shells must stay
   open and be reported.
3. The failure modes vary with deflection (one body leaked only at 0.25), so
   test a SWEEP, never a single setting.

**Fillets: OCCT overshoots the requested deflection.** Torus faces measured
0.497 mm against a requested 0.2 mm, appearing as a few huge triangles down the
middle of an otherwise fine fillet. Fix: `IMeshTools_Parameters.
EnableControlSurfaceDeflectionAllSurfaces = True` (now always on). Afterwards
nothing exceeds the requested deflection. Cost is roughly +50% triangles on tori.

**Japanese names.** Two separate problems:
- SolidWorks writes them as raw Shift-JIS bytes, and OCCT widens most bytes
  straight to characters while decoding any run that happens to be valid UTF-8 -
  so the result is a MIX. `reader.fix_mojibake` rebuilds the byte string (single
  byte below U+0100, UTF-8 above) and tries code pages in PRIORITY order,
  cp932 first. Do NOT compare scores across code pages: gb18030 decodes almost
  anything into confident-looking nonsense. Only touch strings containing
  U+0080..U+00FF; that guard is what stops it mangling already-correct names.
- USD prim names: `Tf.MakeValidIdentifier` applies the old ASCII-only rule and
  turns 'ネジキャップ２' into '_____________'. USD 23.11+ accepts UTF-8
  identifiers and Blender reads them straight into the outliner, so the writer
  now sanitises with `re.sub(r"\W", "_", name, re.UNICODE)` instead. Blender
  IGNORES USD `displayName`, so the prim name is the only route.

Also: assembly occurrence labels carry the STEP entity name ("NAUO223"), not a
part name - prefer the referenced product's name. See [[benn-real-step-files]].
