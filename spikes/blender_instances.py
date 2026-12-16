"""Blender side of the instancing check (run by spikes/instancing_test.py).

    blender -b --python spikes/blender_instances.py -- <file.usda> <report.json>

For every object of a user-made instance group ("instance:" tag):
  - scale 1;
  - for groups with a rotation axis: the object's mesh, in ITS OWN local
    space, is centred on local Z (the origin sits on the axis);
  - all copies of a group have the same local geometry, so they can share
    one mesh -- relinked here, and the world positions must not move.
"""
import bpy, sys, json, collections
args = sys.argv[sys.argv.index("--") + 1:]
path, report = args[0], args[1]
bpy.ops.wm.read_factory_settings(use_empty=True)
ops = {x.identifier for x in bpy.ops.wm.usd_import.get_rna_type().properties}
kw = dict(filepath=path)
if "merge_parent_xform" in ops: kw["merge_parent_xform"] = False
if "property_import_mode" in ops: kw["property_import_mode"] = "ALL"
if "attr_import_mode" in ops: kw["attr_import_mode"] = "ALL"
bpy.ops.wm.usd_import(**kw)

def tag(ob):
    for src in (ob.data, ob):
        for k in ("cad_prototype", "userProperties:cad_prototype", "primvars:cad_prototype"):
            if k in src.keys():
                return str(src[k])
    return ""

mo = [o for o in bpy.data.objects if o.type == "MESH"]
groups = collections.defaultdict(list)
for o in mo:
    t = tag(o)
    if t.startswith("instance:"):
        groups[t].append(o)
out = {"meshes": len(mo), "groups": len(groups), "instanced": sum(map(len, groups.values())),
       "off_scale": sum(1 for o in bpy.data.objects if any(abs(v - 1) > 1e-6 for v in o.scale)),
       "worst_axis_offset": 0.0, "worst_local_diff": 0.0, "worst_world_move": 0.0,
       "datablocks_before": len(bpy.data.meshes)}
for t, obs in groups.items():
    ref = obs[0].data
    rv = [v.co.copy() for v in ref.vertices]
    size = max((max(c[i] for c in rv) - min(c[i] for c in rv)) for i in range(3)) or 1
    # origin on the axis: centre of the local bounding box in X and Y
    cx = (max(c.x for c in rv) + min(c.x for c in rv)) / 2
    cy = (max(c.y for c in rv) + min(c.y for c in rv)) / 2
    out.setdefault("axis_offsets", {})[t] = max(abs(cx), abs(cy)) / size
    for o in obs[1:]:
        cv = [v.co for v in o.data.vertices]
        if len(cv) != len(rv):
            out["worst_local_diff"] = float("inf"); continue
        out["worst_local_diff"] = max(out["worst_local_diff"],
                                      max((a - b).length for a, b in zip(rv, cv)) / size)
        # relink: share the reference datablock; world positions must not move
        before = [o.matrix_world @ v.co for v in o.data.vertices]
        o.data = ref
        after = [o.matrix_world @ v.co for v in o.data.vertices]
        out["worst_world_move"] = max(out["worst_world_move"],
                                      max((a - b).length for a, b in zip(before, after)))
for me in list(bpy.data.meshes):
    if me.users == 0:
        bpy.data.meshes.remove(me)
out["datablocks_after"] = len(bpy.data.meshes)
json.dump(out, open(report, "w"))
print("BLENDER_REPORT", json.dumps({k: v for k, v in out.items() if k != "axis_offsets"}))
