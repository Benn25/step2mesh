---
name: per-part-quality-and-bsplines
description: Per-part tessellation quality with mesh caching, and why circular holes tessellate unevenly
metadata:
  type: project
---

**Per-part quality.** `QUALITY_LEVELS` in gui/main.py maps a level name to
(deflection multiplier, angle multiplier): Draft 4.0/1.8, Normal 1/1, Fine
0.35/0.55, Ultra 0.12/0.3. `MainWindow._quality` maps proto_key -> level, and
`_params_for(proto)` layers it over the global sliders. Set it from the
right-click menu on a selection, in the tree or the viewport. Pair it with
"Select by size..." (bodies sized by bounding-box diagonal): select the small
hardware -> Draft, select the big cosmetic parts -> Fine.

`TessellateWorker` now takes a `params_for` callable plus a mesh CACHE keyed on
(proto key, params signature). Changing one part re-tessellates only that part -
measured 1.8 s instead of ~14 s, and a repeat with everything cached is 0.8 s.

**Why circular holes come out unevenly divided** (Benn's Body 105 of the valve):
EVERY edge in that body is a B-SPLINE - SolidWorks exported not a single
analytic circle (925 of 925). OCCT discretises a B-spline by PARAMETER, and a
rational B-spline circle has non-uniform parametrisation, so segment lengths on
one edge ranged 0.021..0.198 mm, ratios up to 11:1. That single cause explains
both the uneven cylindrical hole and the chaotic small fillets, since a fillet's
boundary is those same edges.

NOT fixable through OCCT here: `ShapeCustom::ConvertToAnalytical` is not exposed
in OCP (only BSplineRestriction / ConvertToRevolution / ConvertToBSpline), and
`ShapeCustom_Curve` exposes only ConvertToPeriodic. Replacing the 3D curve by
hand breaks the pcurves' parameter ranges. The real fix is to re-discretise
circular edges uniformly AND re-mesh every face touching them - i.e. owning the
mesher for those faces.

Practical lever meanwhile: MinSize (the "Min edge length" slider). On Body 105 at
deflection 0.2, MinSize=0.15 took the median segment ratio from 1.42 to 1.00 and
the worst from 11.1 to 3.8 - but it also halves the triangle count, so it is a
blunt instrument, not a fix. See [[structured-tessellation]].
