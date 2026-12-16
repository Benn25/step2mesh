---
name: step-fbx-converter-env
description: Toolchain and Blender install locations for the STEP->USD converter project
metadata:
  type: reference
---

Project: H:\Working\programming\Converter step-FBX - a STEP -> USD converter feeding
Blender, preserving assembly hierarchy (empties), instancing, and watertight solids.
Target format switched from FBX to USD on 2026-08-28 (Benn: "USD, it's the future anyway").

Environment (set up 2026-08-28):
- `.venv` in the project root, **Python 3.12.10** (installed via winget alongside a
  pre-existing 3.14 which is too new for the OCCT bindings).
- Bare `python` on PATH is the Microsoft Store alias and FAILS - always use
  `./.venv/Scripts/python.exe`.
- Packages: `cadquery-ocp` 7.9.3.1.1 (OCCT bindings, module namespace is `OCP.*`),
  `usd-core` 26.8, numpy, VTK 9.6.2 (pulled in by cadquery-ocp), `PySide6` 6.11.2.
  VTK's `vtkmodules.qt.QVTKRenderWindowInteractor` auto-detects and binds PySide6.
- Run the GUI: double-click `run_gui.bat`, or `.venv/Scripts/python.exe run_gui.py`.
  `run_gui.py` self-heals: if launched on an interpreter without the deps (a
  double-click or `py run_gui.py` uses system Python 3.14) it re-execs on the
  venv interpreter. Benn hit this - the GUI 'died as soon as I launch it' was
  simply the wrong Python, with the console window vanishing before the
  ModuleNotFoundError could be read. Keep the .bat on python.exe not pythonw.exe
  so failures stay visible, and keep its filename free of spaces.
- Run the CLI: `.venv/Scripts/python.exe -m stepusd.cli <file.step>`
- Regenerate the test fixture: `.venv/Scripts/python.exe spikes/make_test_step.py`
- Headless GUI check with screenshots: `.venv/Scripts/python.exe spikes/gui_smoke.py`

OCP binding gotchas hit so far: XDE shape-tool queries are STATIC (`IsAssembly_s`,
`GetReferredShape_s`, `GetComponents_s`); `XCAFDoc_ColorTool.GetColor` takes a
TopoDS_Shape, not a TDF_Label; colour constants live on `Quantity_NameOfColor`;
`gp_Trsf` has NO copy constructor - use `a.Multiplied(b)` to compose.

Blender is a portable install, NOT on PATH and not in Program Files:
`C:\no install prog\blender\stable\blender-{4.5.13-lts.daeeeca98fb0,
5.1.2-stable.ec6e62d40fa9, 5.2.1-lts.9e2066aef7ef}\blender.exe`
Config dirs for 3.6 through 5.2 exist under AppData\Roaming\Blender Foundation.
