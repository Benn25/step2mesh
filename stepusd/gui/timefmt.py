"""How long a body took to mesh, as the outliner shows it.

Benn's format: at most three digits, no padding --

    34ms   526ms   1.25s   12.5s   125s        valid
    035ms  1.4s    1542ms                      not

so below a second it is whole milliseconds, and from a second up it is three
significant figures in seconds. The colour is ABSOLUTE (not relative to the
model's slowest body): green at 0, yellow at 4 s, red from 8 s on, so the same
colour means the same cost on every model.
"""

WORST = 8.0     # seconds: full red


def fmt_duration(seconds: float) -> str:
    ms = seconds * 1000.0
    if ms < 0.5:
        return "<1ms"
    r = int(round(ms))
    if r < 1000:
        return f"{r}ms"
    s = seconds
    if s < 9.995:
        return f"{s:.2f}s"
    if s < 99.95:
        return f"{s:.1f}s"
    if s < 999.5:
        return f"{s:.0f}s"
    m = s / 60.0                       # past 999 s: minutes, same 3-digit rule
    return f"{m:.2f}min" if m < 9.995 else (f"{m:.1f}min" if m < 99.95 else f"{m:.0f}min")


def time_rgb(seconds: float) -> tuple:
    """0 s green -> 4 s yellow -> 8 s+ red, as 0-255 RGB."""
    t = max(0.0, min(1.0, seconds / WORST))
    green, yellow, red = (80, 200, 90), (235, 200, 60), (240, 75, 65)
    a, b, u = (green, yellow, t / 0.5) if t < 0.5 else (yellow, red, (t - 0.5) / 0.5)
    return tuple(int(round(a[i] + (b[i] - a[i]) * u)) for i in range(3))
