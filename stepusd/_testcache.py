"""Pick a cached model for the test scripts, deterministically.

The spikes used to take `glob.glob(".cache/*")[0]` -- whatever the filesystem
returned first. Opening a couple of new STEP files silently switched the whole
suite onto a 1-body model, and tests written for the valve failed on assertions
that had nothing to do with the change being tested. Size-ordered, and limited to
the reference models in the project folder (see _entries).
"""
import glob
import os


_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _entries():
    """Caches of the REFERENCE models only -- the STEP files that live in the
    project folder -- biggest first.

    Size order alone was not enough: opening a client's 954-body gearbox from
    another drive put it ahead of the valve, and every spike written for the
    valve (including the watertight sweep) silently ran on the gearbox instead.
    A cache whose source is elsewhere is a user's file, not a test fixture.
    """
    import json
    out = []
    for c in glob.glob(os.path.join(_ROOT, ".cache", "*")):
        j = os.path.join(c, "scene.json")
        if not (os.path.isdir(c) and os.path.exists(j)):
            continue
        try:
            with open(j, encoding="utf-8") as f:
                src = json.load(f).get("source", "")
        except Exception:
            continue
        if src and os.path.normcase(os.path.dirname(src)) != os.path.normcase(_ROOT):
            continue
        out.append((os.path.getsize(j), c))
    return sorted(out, reverse=True)


def biggest(exclude_handle: bool = False) -> str:
    for _n, c in _entries():
        if exclude_handle and "handle" in c:
            continue
        return c
    raise SystemExit("no cached model found; open a STEP in the GUI first")


def with_open_shells() -> str:
    """A cached model that actually has open shells, for the repair tests."""
    from .loadproc import load_cache
    for _n, c in _entries():
        try:
            doc = load_cache(c)
        except Exception:
            continue
        if sum(p.open_bodies for p in doc.protos.values()):
            return c
    raise SystemExit("no cached model with open shells found")


def valve() -> str:
    """The valve, by what it IS (164 bodies, one part), not by its position in
    a listing -- the reference model most of CLAUDE.md's numbers are for."""
    from .loadproc import load_cache
    for _n, c in _entries():
        try:
            doc = load_cache(c)
        except Exception:
            continue
        if (len(doc.protos) == 1
                and sum(len(p.bodies) for p in doc.protos.values()) == 164):
            return c
    raise SystemExit("valve cache not found; open the valve STEP in the GUI first")
