"""Which bodies can be seen from outside the assembly?

Benn's case: a heavy assembly where only the outer shell matters, so the inner
parts should not have to be meshed, tuned or exported. His proposal was to cast
rays outward from points on each part and call a part visible if one escapes.

This does the same thing from the other end, on the GPU. Each body is drawn in
a flat colour that encodes its index, the whole assembly is rendered from many
directions around it, and every index that lands on at least one pixel is a body
that a ray from outside reaches. One 1024 x 1024 view is a million rays, so a few
dozen views sample far more densely than rays cast per part ever could, and it
costs a couple of seconds.

The failure mode is the one Benn asked for: a part is only ever reported
visible if it really was the first thing a ray met, so there are no invented
hits. What can be missed is a part smaller than a pixel, or one seen only from a
direction between the sampled ones, and those are the parts that are cheapest
to add back by hand.
"""
from __future__ import annotations

import math

import numpy as np
from vtkmodules.vtkRenderingCore import (vtkActor, vtkPolyDataMapper,
                                         vtkRenderer, vtkRenderWindow,
                                         vtkWindowToImageFilter)
from vtkmodules.util.numpy_support import vtk_to_numpy


def sphere_directions(n: int) -> list:
    """n roughly even unit vectors on the sphere (Fibonacci lattice)."""
    out = []
    golden = math.pi * (3.0 - math.sqrt(5.0))
    for i in range(n):
        z = 1.0 - 2.0 * (i + 0.5) / n
        r = math.sqrt(max(0.0, 1.0 - z * z))
        t = golden * i
        out.append((r * math.cos(t), r * math.sin(t), z))
    return out


def _id_rgb(i: int):
    """Body i -> a colour the framebuffer gives back exactly. 0 is background."""
    v = i + 1
    return ((v & 0xFF) / 255.0, ((v >> 8) & 0xFF) / 255.0,
            ((v >> 16) & 0xFF) / 255.0)


def visible_from_outside(actors, n_views: int = 64, size: int = 1024,
                         min_pixels: int = 1, progress=None) -> dict:
    """Pixel count per actor index over all views, for actors that were seen.

    `actors` is a list of vtkActor (only their mapper input and user matrix are
    used, so the viewport's own actors are untouched). Invisible actors in that
    list are still tested -- hiding a part in the viewport must not make it
    disappear from this question.
    """
    if not actors:
        return {}
    ren = vtkRenderer()
    ren.SetBackground(0, 0, 0)
    ren.GradientBackgroundOff()
    win = vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(0)          # blended edge pixels would decode to wrong ids
    win.SetSize(size, size)
    win.AddRenderer(ren)

    mappers = {}
    for i, src in enumerate(actors):
        data = src.GetMapper().GetInput()
        mp = mappers.get(id(data))
        if mp is None:
            mp = vtkPolyDataMapper()
            mp.SetInputData(data)
            mp.ScalarVisibilityOff()        # material colours would hide the id
            mappers[id(data)] = mp
        a = vtkActor()
        a.SetMapper(mp)
        if src.GetUserMatrix() is not None:
            a.SetUserMatrix(src.GetUserMatrix())
        p = a.GetProperty()
        p.LightingOff()
        p.SetColor(*_id_rgb(i))
        ren.AddActor(a)

    ren.ResetCamera()
    x0, x1, y0, y1, z0, z1 = ren.ComputeVisiblePropBounds()
    cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
    radius = 0.5 * math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2 + (z1 - z0) ** 2)
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetParallelScale(radius * 1.02)

    grab = vtkWindowToImageFilter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    grab.SetInputBufferTypeToRGB()

    counts = np.zeros(len(actors) + 1, dtype=np.int64)
    dirs = sphere_directions(n_views)
    for k, (dx, dy, dz) in enumerate(dirs):
        cam.SetFocalPoint(cx, cy, cz)
        cam.SetPosition(cx + dx * radius * 3, cy + dy * radius * 3,
                        cz + dz * radius * 3)
        up = (0, 0, 1) if abs(dz) < 0.9 else (0, 1, 0)
        cam.SetViewUp(*up)
        cam.OrthogonalizeViewUp()
        ren.ResetCameraClippingRange()
        win.Render()
        grab.Modified()
        grab.Update()
        px = vtk_to_numpy(grab.GetOutput().GetPointData().GetScalars())
        ids = (px[:, 0].astype(np.int64) | (px[:, 1].astype(np.int64) << 8)
               | (px[:, 2].astype(np.int64) << 16))
        counts += np.bincount(ids, minlength=counts.size)[:counts.size]
        if progress:
            progress(k + 1, len(dirs))
    win.Finalize()
    return {i: int(counts[i + 1]) for i in range(len(actors))
            if counts[i + 1] >= min_pixels}
