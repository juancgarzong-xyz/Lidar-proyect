"""Merge the two Skyrock LiDAR scans into one Blender scene.

Run from the repository root:

    blender --background --python scripts/merge_in_blender.py
    # or, with the `bpy` pip package:
    python scripts/merge_in_blender.py

Outputs:
    blender/skyrock_merged.blend  (aligned scans + one joined object, textures packed)
    blender/skyrock_merged.glb    (joined model for viewers / other tools)

The alignment transform comes from models/alignment.json (see scripts/align_scans.py).
"""
import json
import os

import bpy
from mathutils import Matrix

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MODELS = os.path.join(ROOT, "models")
OUT_DIR = os.path.join(ROOT, "blender")
JOIN = True  # False keeps the two scans as separate (already aligned) objects

# OBJ is Y-up; Blender is Z-up. Blender's OBJ importer maps (x, y, z) -> (x, -z, y).
OBJ_TO_BLENDER = Matrix(((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def import_scan(name):
    before = set(bpy.data.objects)
    bpy.ops.wm.obj_import(filepath=os.path.join(MODELS, name, "model.obj"))
    ob = next(o for o in bpy.data.objects if o not in before)
    ob.name = ob.data.name = name
    for slot in ob.material_slots:  # both scans ship a material called material_0
        slot.material.name = f"{name}_material"
        for node in slot.material.node_tree.nodes:
            if node.type == "TEX_IMAGE" and node.image:
                node.image.name = f"{name}.jpg"
    return ob


def main():
    with open(os.path.join(MODELS, "alignment.json")) as f:
        cfg = json.load(f)
    t_obj = Matrix(cfg["skyrock_2_to_skyrock_1"])
    t_blender = OBJ_TO_BLENDER @ t_obj @ OBJ_TO_BLENDER.inverted()
    floor_lift = Matrix.Translation((0, 0, -cfg["floor_height_obj_y"]))  # floor at Z=0

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"

    s1 = import_scan("skyrock_1")
    s2 = import_scan("skyrock_2")
    s1.matrix_world = floor_lift @ s1.matrix_world
    s2.matrix_world = floor_lift @ t_blender @ s2.matrix_world

    for ob in (s1, s2):  # bake transforms so the geometry itself is aligned
        bpy.context.view_layer.objects.active = ob
        ob.select_set(True)
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

    if JOIN:
        bpy.ops.object.select_all(action="DESELECT")
        s1.select_set(True)
        s2.select_set(True)
        bpy.context.view_layer.objects.active = s1
        bpy.ops.object.join()
        merged = bpy.context.view_layer.objects.active
        merged.name = merged.data.name = "Skyrock_merged"
        bpy.ops.object.origin_set(type="ORIGIN_GEOMETRY", center="BOUNDS")

    # Simple light + camera so the file renders out of the box
    bpy.ops.object.light_add(type="SUN", location=(0, 0, 6))
    bpy.context.object.data.energy = 3
    target = bpy.data.objects.new("CameraTarget", None)
    scene.collection.objects.link(target)
    target.location = (0, 0, 1.0)
    if JOIN:
        target.location = (merged.location.x, merged.location.y, 1.0)
    bpy.ops.object.camera_add(location=(target.location.x - 6, target.location.y - 6, 7.5))
    cam = bpy.context.object
    cam.data.lens = 40
    track = cam.constraints.new("TRACK_TO")
    track.target = target
    track.track_axis, track.up_axis = "TRACK_NEGATIVE_Z", "UP_Y"
    scene.camera = cam

    os.makedirs(OUT_DIR, exist_ok=True)
    bpy.ops.file.pack_all()
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, "skyrock_merged.blend"), compress=True)
    bpy.ops.object.select_all(action="DESELECT")
    bpy.ops.export_scene.gltf(
        filepath=os.path.join(OUT_DIR, "skyrock_merged.glb"),
        export_format="GLB",
        use_selection=False,
        export_lights=False,
        export_cameras=False,
    )
    print("Saved", OUT_DIR)


if __name__ == "__main__":
    main()
