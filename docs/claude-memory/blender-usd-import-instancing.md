---
name: blender-usd-import-instancing
description: Blender's USD importer never produces linked duplicates; how to get empties+children AND shared mesh data
metadata:
  type: project
---

Blender's USD importer (verified on 4.5.13, 5.1.2, 5.2.1 on 2026-08-28) gives you
an either/or, never both:

- `support_scene_instancing=True` + USD `instanceable=true` -> COLLECTION instances
  (empties instancing a collection; mesh objects orphaned in prototype collections).
  Benn does NOT want this - he wants Fusion-360-style empties with mesh children.
- Any other combination -> correct empty hierarchy with parented meshes, but every
  mesh datablock is DUPLICATED. No option yields linked duplicates.

Working recipe for "empties + children AND shared mesh data":
1. Emit plain internal references (NOT `instanceable`), and tag each mesh prim with
   the prototype's UNIQUE KEY (the XDE label entry, not the display name - two parts
   can share a name). Write it under BOTH `userProperties:cad_prototype` and
   `primvars:cad_prototype`: Blender surfaces the userProperties one as a clean
   `cad_prototype` custom property, primvars keeps its namespace, and which arrives
   varies by version. Writing both costs nothing.
2. Import with `support_scene_instancing=False, merge_parent_xform=False`, plus
   `attr_import_mode='ALL'` (Blender 4.x) / `property_import_mode='ALL'` (5.x).
3. Post-import script reads the tag off `obj.data` and reassigns `obj.data` to one
   shared datablock per prototype. NEVER fall back to matching on mesh name: every
   body imports as "Body"/"Body.001", so a name fallback silently merges the whole
   assembly onto one datablock (every part becomes whichever body came first).

`merge_parent_xform` defaults to True and will COLLAPSE the component empties into
their mesh child - must be False or the hierarchy is lost.

Importer option names drift between versions (`attr_import_mode` -> `property_import_mode`,
`import_subdiv` -> `import_subdivision`), so probe `bpy.ops.wm.usd_import.get_rna_type().properties`
rather than hardcoding. See [[occt-watertight-tessellation]].
