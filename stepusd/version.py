"""The app's version, read from git so it can never be forgotten or go stale.

    v8 (1a2b3c4, 2026-12-04)                     a committed state
    v8 (1a2b3c4, 2026-12-04)  + local changes    uncommitted changes on top

The number is the commit count on the current branch, so a higher number is
always newer -- which is the one thing Benn wants to check at a glance ("to be
sure I am using the last version"). A copy without a .git folder (a stripped
deployment) falls back to a VERSION file beside the package, if one was
written, and otherwise says so rather than inventing a number.
"""
import os
import subprocess

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_cached = None


def _git(*args):
    r = subprocess.run(
        ["git", *args], cwd=_ROOT, capture_output=True, text=True, timeout=5,
        # pythonw has no console: without this every call flashes one
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if r.returncode != 0:
        raise OSError(r.stderr.strip())
    return r.stdout.strip()


def version() -> str:
    global _cached
    if _cached is not None:
        return _cached
    try:
        n = _git("rev-list", "--count", "HEAD")
        sha, day = _git("log", "-1", "--format=%h %cs").split()
        dirty = _git("status", "--porcelain", "--untracked-files=no")
        _cached = f"v{n} ({sha}, {day})" + ("  + local changes" if dirty else "")
    except Exception:
        try:
            with open(os.path.join(_ROOT, "VERSION"), encoding="utf-8") as f:
                _cached = f.read().strip() or "version unknown"
        except OSError:
            _cached = "version unknown"
    return _cached


def write_version_file() -> str:
    """Freeze the current version into VERSION, for a copy shipped without git."""
    v = version()
    with open(os.path.join(_ROOT, "VERSION"), "w", encoding="utf-8") as f:
        f.write(v + "\n")
    return v


if __name__ == "__main__":
    print(version())
