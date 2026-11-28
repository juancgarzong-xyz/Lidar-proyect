# Lidar-proyect — Skyrock

Two LiDAR scans of the same room (Skyrock), aligned and merged into a single Blender model.

![Merged floor plan (ceiling removed)](docs/merged_plan.png)

## Contents

| Path | What it is |
|---|---|
| `raw/Skyrock_1_lidarDataSet.zip`, `raw/Skyrock_2_lidarDataSet.zip` | Original uploads |
| `models/skyrock_1/`, `models/skyrock_2/` | Extracted scans (`model.obj` + `model.mtl` + `model.jpg` texture) |
| `models/alignment.json` | Transform that places scan 2 in scan 1's coordinate system |
| `blender/skyrock_merged.blend` | **Merged Blender scene** (textures packed, floor at Z = 0) |
| `blender/skyrock_merged.glb` | Same merged model as glTF binary |
| `scripts/align_scans.py` | Computes the alignment (FPFH + RANSAC, then colored ICP) |
| `scripts/merge_in_blender.py` | Imports both scans in Blender, applies the alignment and joins them |

## How the merge works

Each scan has its own origin and orientation. Both are gravity-aligned (Y up in the OBJ), so the
alignment only needs a rotation about the vertical axis plus a translation:

* rotation ≈ **−15.7°** about the vertical axis, translation ≈ (−0.28, −0.11, −0.35) m
* final ICP: ~1 cm RMS on overlapping surfaces

The walls of both scans coincide after alignment (red = scan 1, blue = scan 2):

![Alignment check](docs/alignment_overlay.png)

Scan 1 covers the long part of the room (desk wall, wooden floor strip); scan 2 covers the L-shaped
end (rug, desks, alcove). They overlap in the middle of the room.

In the `.blend` the result is one object, `Skyrock_merged`, with two materials (one texture per
scan). Overlapping areas contain both surfaces, so you may see slight texture flicker there.
Set `JOIN = False` in `scripts/merge_in_blender.py` to keep the two scans as separate (aligned)
objects instead.

## Regenerate

```bash
pip install numpy pillow open3d bpy   # or use Blender itself for the second step
python scripts/align_scans.py         # optional: recomputes models/alignment.json
python scripts/merge_in_blender.py    # or: blender --background --python scripts/merge_in_blender.py
```
