"""Flatten the assembly tree into placed occurrences with world transforms."""
from __future__ import annotations
from dataclasses import dataclass

from OCP.gp import gp_Trsf


@dataclass
class Occurrence:
    """One placed instance of a prototype, with its world transform."""
    name: str            # display name
    path: str            # full assembly path, e.g. "Top/BracketAsm/Screw"
    proto_key: str
    world: gp_Trsf
    depth: int


def segments(nodes) -> list:
    """One PATH SEGMENT per sibling: its name, made unique among its siblings.

    Paths are the key for selection, hiding, ignoring and export-selected, and
    they used to be the bare names. CATIA names every placed part after its
    part TYPE, so on a client gearbox five DIFFERENT O-rings were all
    "RING-O" under one parent: they shared one key, and a quality set on one
    could land on another. A repeated name now gets "#1", "#2", ... in sibling
    order, so every placed part has its own key. Display names are untouched.

    Every place that builds a path (flatten, the outliner, the writer) must use
    this, or their keys stop matching.
    """
    from collections import Counter
    total = Counter(n.name for n in nodes)
    seen = Counter()
    out = []
    for n in nodes:
        if total[n.name] == 1:
            out.append(n.name)
        else:
            seen[n.name] += 1
            out.append(f"{n.name}#{seen[n.name]}")
    return out


def join(path: str, seg: str) -> str:
    return f"{path}/{seg}" if path else seg


def flatten(doc) -> list[Occurrence]:
    out: list[Occurrence] = []

    def walk(node, seg, parent_trsf: gp_Trsf, path: str, depth: int):
        world = parent_trsf.Multiplied(node.matrix)   # returns a new gp_Trsf
        here = join(path, seg)
        if node.proto is not None:
            out.append(Occurrence(name=node.name, path=here,
                                  proto_key=node.proto.key, world=world,
                                  depth=depth))
        for ch, s in zip(node.children, segments(node.children)):
            walk(ch, s, world, here, depth + 1)

    for r, s in zip(doc.roots, segments(doc.roots)):
        walk(r, s, gp_Trsf(), "", 0)
    return out


def to_matrix16(t: gp_Trsf) -> list:
    """gp_Trsf -> row-major 4x4 as VTK expects (translation in last COLUMN)."""
    return [t.Value(1, 1), t.Value(1, 2), t.Value(1, 3), t.Value(1, 4),
            t.Value(2, 1), t.Value(2, 2), t.Value(2, 3), t.Value(2, 4),
            t.Value(3, 1), t.Value(3, 2), t.Value(3, 3), t.Value(3, 4),
            0.0, 0.0, 0.0, 1.0]
