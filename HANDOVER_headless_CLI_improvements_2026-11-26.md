# STEP -> USD converter: headless / CLI improvements (handover for the session that maintains the converter)

Written 2026-11-26 by the Claude chat session working with Benn on a boat video project. I drove the converter
**headless** for the first time (Yanmar 4LV250 + KMH50A engine, 53 MB Pro/E STEP) and had to work around several gaps.
Everything below comes from that run. Nothing in the converter was changed. Respect `CLAUDE.md` ("one rule": a closed
solid never exports as a non-watertight mesh). All items below are **CLI / orchestration / writer metadata only**, none needs a
change in `tessellate.py`.

## What I ran (reproduction)

Input: `4LV x KMH50A.stp` (Pro/E, mm, 86 products / 124 instances / 60 solid BReps / ~18k faces; the file is a full
OPTIONS assembly: two engine bases, 2 elbows, 3 alternator variants, dipstick, pan). I need ONE configuration out of it.

```
.venv\Scripts\python.exe -m stepusd.cli "4LV x KMH50A.stp" -o "4LV x KMH50A_std.usda" --deflection 0.2 --angle 20
```

Result: 116.19 s, 68 prototypes, 883,315 triangles authored (1,191,474 as placed), 378,193 quads of 505,122 faces,
6,167 grid faces. Verdict line: `298 with holes, 1 non-manifold`, `NOT SOLIDS: 8 part(s)`. Exit code 1.

Then a separate pxr script (venv python) to remove the unwanted variants and write binary:

```python
st = Usd.Stage.Open(src)
for n in ["_01_4LV195_BASE_ASM", "_03_MIXING_ELBOW_HIGHRISER_ASM", "_04_ALTERNATOR_2ND_MV_ASM",
          "_04_ALTERNATOR_2ND_VALEO_ASM", "_05_OPPOSITE_DIPSTICK_ASM"]:
    st.RemovePrim("/_00_4LV_FULL_ASM/" + n)
st.GetRootLayer().Export(dst_usdc)      # 94.1 MB .usda -> 29.9 MB .usdc
```

Every one of those post-steps should be a CLI flag.

## Bugs / problems found

1. **Authored `extent` is in millimetres, points are in metres (real bug, P1).** Mesh `.../_4LV150_047/Body`: points x 0.099..0.217
   but `extent = [(99.0, 241.7, -200.3), (217.0, 375.8, 305.2)]`. `UsdGeom.BBoxCache` on the output therefore returns
   1299 x 833 x 2627 "m" for an engine that is really 0.757 x 0.773 x 1.149 m (I measured by transforming the points with
   `XformCache`). Blender ignores extents, so the import looks right, but usdview/Houdini/Omniverse/any pxr consumer will frame, cull and
   compute bounds wrongly. Fix in `writer.py`: author extents in the same unit as the points (or call
   `UsdGeom.Boundable.ComputeExtentFromPlugins`). Add a test: compare `extent` with the min/max of `points` for every mesh.
2. **Watertight verdict mixes two different things (P1, needs a check).** `298 with holes` counts MESHES, `NOT SOLIDS: 8 part(s)` counts
   PARTS (a part such as `GEAR_COOLER` holds 25-29 shell bodies, so 8 open parts can give ~290 leaking meshes). The report also lists
   the same name several times (`4LV150_034` twice, `D20672-3320X_SW0001` seven times, once per body) and cuts the part list at 6 while
   saying 8. As written, Benn cannot tell "open shell that Pro/E never closed (expected)" from "closed solid that failed to seal (violates
   the one rule)". Split the verdict: `leaks from open source shells: N meshes in M parts (expected)` and
   `leaks from CLOSED SOLIDS: N (must be 0)`. I did NOT verify that the second number is 0 for this model; please check it.
3. **Exit code is unusable for scripting (P1).** Any leak returns 1, so a model with legitimately open shells (Pro/E surface models) always
   "fails". Proposed: 0 = ok (open source shells allowed), 1 = a closed solid did not seal, 2 = input/convert error. Add
   `--strict` to make open shells fail too.
4. **Defaults differ between CLI and the rest (check, P3).** CLI: `--deflection 0.1`, `--grid-aspect 8.0`. GUI "Standard" preset: 0.2 /
   20 deg. `MeshParams.grid_aspect` default is 1.6. Probably intentional, but then the comment "keep the headless path in step with the GUI"
   is not true for these. Please confirm or align, and print the effective parameters at the top of the run.
5. **Output name sanitising changes names (note, P3).** STEP product `00_4LV_FULL_ASM` becomes prim `_00_4LV_FULL_ASM`, `D20672-3320X` becomes
   `D20672_3320X`. Any new name filter must match both the original STEP name and the sanitised prim name.
6. **Only text `.usda` is written (P2).** 94 MB vs 30 MB as `.usdc`; Blender imports the binary one much faster. Choose the format by the `-o`
   extension (`.usd/.usdc/.usda`, optionally `.usdz`).

## Wanted CLI features (priority order)

**P1: select what to export (the thing I had to script around)**
- `--include PATTERN` / `--exclude PATTERN`, repeatable, glob on the assembly path (e.g. `/00_4LV_FULL_ASM/01_4LV195_BASE_ASM`) or on a bare
  component name. Excluding a component removes its whole subtree. Prototypes that end up unused must not be tessellated at all (saves time)
  and must not be written. Same semantics as GUI "Export selected": kept parts stay at their real position under their real parents.
- `--list-tree [--json]`: print the assembly tree WITHOUT tessellating (name, STEP name, sanitised prim path, instance count, bodies,
  solid/shell flag, bbox in metres). `loadproc` already caches the BRep + JSON scene in ~0.4 s, so this should be near-instant. I had to open
  the finished USD with pxr just to learn the names of the variants.

**P1: quality control per part (GUI has it, CLI does not)**
- `--preset NAME` reading `quality_presets.json` (Draft / Standard / Fine / Ultra / ...), searched next to the app and in `paths.settings_path`.
- `--override "PATTERN:deflection=0.05,angle=10[,quads=0,grid=0]"`, repeatable, same pattern syntax as include/exclude; or `--rules rules.json`.
  Later rules win. Print which parts each rule matched and warn on a rule that matched nothing.
- Replay what Benn did in the GUI: `--session FILE` reading the per-part overrides AND forced loop cuts the GUI stores (I did not check where
  or how the GUI persists them; `*.step.dioptra` seems to be only a BRep/name cache). If sessions are not persisted today, add "Save session"
  in the GUI and a `--session` flag in the CLI, so a tuned model can be re-exported headless without clicking again.

**P2: machine-readable control for an agent driving it**
- `--report-json PATH`: per-part stats (name, prim path, deflection/angle used, tris, quads %, watertight, open-shell flag, seconds), plus totals,
  effective parameters and warnings. Replace parsing of the console text.
- `--progress-file PATH` (JSON lines: `{"i":12,"n":68,"name":"...","t":41.2}`) or `--progress json` on stdout. The `\r`-overwriting progress line is
  unreadable from a log file. Also `--quiet`. Flush often.
- Run detached from a parent that may exit: write the final line `DONE exit=<code> out=<path>` to the progress file, and write the USD to
  `out.tmp` then rename, so a half-written file is never mistaken for a finished one (during my run the output existed at 0 MB for ~30 s before it filled).
- `--jobs N` (the multicore pass exists in `parallel.py`; expose it) so Benn can leave cores free while he works in Blender.
- `--cache-dir` / reuse of the STEP cache: re-running the same STEP with another deflection should skip STEP parsing. Print "cache hit/miss".

**P2: placement and units for the target scene**
- `--up-axis` (GUI already offers +-X/+-Y/+-Z; CLI does not) and `--rotate RX,RY,RZ`, `--origin {keep,bbox-center,bbox-bottom,component:NAME}`.
  The Yanmar engine comes out Z-up with its shaft along +Z; I want the shaft along a chosen axis and the pivot at the flywheel, without a Blender step.
- `--scale S` (uniform, applied to the root xform, points stay at true size) for cases like "make the powertrain 2.5x bigger for a 22 m yacht".

**P3: materials**
- Pro/E often exports without colours, so everything arrives as one grey material. `--material-map map.json` (glob -> {name, rgb}) so parts get
  named materials at export (e.g. `*PAN*` -> `engine_pan`, `*ELBOW*` -> `exhaust`). Keep the instance-colour debug mode.
- `--name-prefix` / `--strip-prefix` for the sanitised names (leading `_` from digit-initial names is ugly in Blender).

**P3: library entry point**
- `stepusd.api.convert_file(step, out, *, include, exclude, rules, preset, ...) -> dict` (the same dict as `--report-json`), with `cli.py` as a thin wrapper,
  so another tool can call it in-process instead of spawning a console process.

## Acceptance test (use the Yanmar file as the regression)

File: `<client folder>\4LV x KMH50A.stp` (not in this repo) (53 MB).

```
python -m stepusd.cli "4LV x KMH50A.stp" -o clean.usdc --preset Standard \
  --exclude 01_4LV195_BASE_ASM --exclude 03_MIXING_ELBOW_HIGHRISER_ASM \
  --exclude 04_ALTERNATOR_2ND_MV_ASM --exclude 04_ALTERNATOR_2ND_VALEO_ASM --exclude 05_OPPOSITE_DIPSTICK_ASM \
  --report-json clean.json --progress-file clean.progress
```
Expected: 6 top components under `_00_4LV_FULL_ASM` (250 base, inboard, marine gear, standard elbow, single alternator, standard pan),
111 meshes, ~496k authored triangles, world size 0.757 x 0.773 x 1.149 m (measured with per-mesh `XformCache`, not `BBoxCache`),
every mesh's `extent` equal to the min/max of its `points`, output `.usdc` about 30 MB, exit code 0 despite the open shells, and
`leaks from CLOSED SOLIDS: 0`. Bonus: it must be faster than the 116 s of the full run because the excluded subtrees are not tessellated.

## Side notes

- Benn works in Blender while the converter runs, so keep the default process priority low or expose `--jobs`.
- Windows: bare `python` is the Store alias; always `.venv\Scripts\python.exe` (already in CLAUDE.md). I launched the CLI from another process
  with `CREATE_NO_WINDOW` and `cwd` = the converter folder; nothing else was needed.

## Field note from Benn (2026-11-26, after importing the Yanmar result at 0.2 mm / 20 deg, default min size)

- Cones and domes came out badly (the rest was "spot on"). What fixes it in his experience: a **large `--min-size`, 0.4 mm or more**
  (the CLI default is 1.6 x deflection = 0.32 mm here). Please consider (a) a per-surface-type minimum (cones/spheres/tori get a higher
  floor than planes and cylinders), or at least (b) making `--min-size` part of the per-part `--override` / preset syntax above, and (c)
  recording `min_size` in `quality_presets.json` (the presets currently store deflection and angle only, no min size).
- He re-meshes the bad parts in the GUI and uses "Export selected", so this is about making the headless path reproduce that result
  (`--session` / `--override`), not about replacing the GUI.

## Added by Benn (2026-11-26): GUI panel must follow the selection

When a part is selected, the right-hand quality panel should show the settings that part was ACTUALLY meshed with
(its preset, its custom values, or the global default it sits on). CLAUDE.md says `_load_panel_from_selection` already
does this for CUSTOM bodies, so check what is missing: bodies on a preset, bodies on `_base`, min edge length and the
switches, the active part when several are selected. Verify against the mesh's own params, not the dicts.

## Status

Not started. Benn will say when to work on this list (bugs 1-6, CLI features, field note, GUI item above).
