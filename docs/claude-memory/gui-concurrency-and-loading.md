---
name: gui-concurrency-and-loading
description: Why tessellation must be serialized and STEP loading must use a subprocess, not a thread
metadata:
  type: project
---

Two hard constraints in the GUI, both found by reproducing Benn's bug reports
on 2026-08-28.

**Never run two tessellation workers at once.** Tessellation MUTATES the OCCT
shape (`BRepTools.Clean_s` wipes the triangulation, `BRepMesh_IncrementalMesh`
writes a new one). A slider drag that started a second worker on the same
TopoDS_Shape killed the process instantly with no Python traceback - this was
Benn's "crashed, no error, no message" at ~0.1 mm deflection. MainWindow now
keeps one `_worker` plus one `_pending` request: a new request cancels the
running worker and is started from its `finished` signal. Cancellation is
checked per BODY (not per prototype) because a single part can hold 164 bodies.
Also keep a strong reference to a running QThread - a GC'd running QThread aborts.

**STEP loading must be a subprocess, not a QThread.** OCP holds the GIL for the
entire `STEPCAFControl_Reader` read. Measured on the 32 MB file: a background
thread let the main thread run 3 times in 36 s where ~3600 were expected, i.e.
totally frozen. `stepusd/loadproc.py` runs the read in a child process and
hands back `shapes.brep` + `scene.json`; the parent reloads that in ~0.8 s and
stays responsive (measured 390 event-loop iterations/sec during load). Results
are cached on (path, mtime, size), so re-opening a file skips the child entirely.

GUI startup is ~1.2 s in-process. `run_gui.py`'s self-relaunch adds a second
Python spawn, so `run_gui.bat` (which uses the venv interpreter directly) starts
noticeably faster. See [[occt-watertight-tessellation]].

**The child must never depend on the inherited working directory.** It runs
`python -m stepusd.loadproc`, so it needs the project root importable. Opening a
STEP from another folder leaves the process cwd there (the native Windows file
dialog changes it), and the child dies with ModuleNotFoundError -> exit code 1.
This was Benn's "Could not read STEP / loader exited with code 1" on 2026-08-28,
and it only reproduced when the STEP lived outside the project folder. Fix:
`QProcess.setWorkingDirectory(ROOT)` AND `PYTHONPATH=ROOT` in the child env, plus
restoring `os.getcwd()` around every QFileDialog call.

Also set `PYTHONIOENCODING=utf-8` on the child: Benn's console is Japanese
(cp932) and the child prints file paths, so a non-cp932 character in a path or
error message would otherwise kill it with UnicodeEncodeError.

**Surface the child's real output.** The loader parser only understood
`PROGRESS`/`ERROR` prefixes and threw away everything else, so a traceback or
interpreter error became a useless "exited with code 1" dialog. Keep a tail of
unrecognised lines and show them on failure.
