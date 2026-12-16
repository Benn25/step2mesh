"""Find a portable Blender for the round-trip checks, on any of Benn's PCs.

Blender is not on PATH and its folder differs per machine, so the candidates
are tried in order; set STEPUSD_BLENDER_DIR to a `stable` folder (the one that
holds `blender-<version>...\\blender.exe`) to point at another install.
"""
import glob
import os

BASES = [d for d in (
    os.environ.get("STEPUSD_BLENDER_DIR"),
    r"C:\no install prog\blender\stable",               # main dev PC
    r"C:\no install progs\blender foundation\stable",   # second PC (Blender Launcher)
) if d]


def find_blender(prefer_45: bool = True):
    """Path to blender.exe, or None. 4.5 LTS first (what the importer was
    first verified on), then the newest LTS, then the newest anything -- so a
    test does not silently skip after an upgrade."""
    for base in BASES:
        hit = ((sorted(glob.glob(base + r"\blender-4.5*\blender.exe")) if prefer_45 else [])
               or sorted(glob.glob(base + r"\blender-*-lts*\blender.exe"))[-1:]
               or sorted(glob.glob(base + r"\blender-*\blender.exe"))[-1:])
        if hit:
            return hit[0]
    return None
