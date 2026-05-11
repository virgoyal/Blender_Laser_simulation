# Laser Fan Intersection Tool

This Blender add-on creates three laser planes (MINUS/CENTER/PLUS), intersects
them with a mesh, and exports the points to CSV or protobuf (.pb).

## Quick Start (CSV only)

1) Install Blender.
2) Install the add-on.
3) Create a Laser Fan, compute intersections, export CSV.
4) View the CSV with `laser_fan_viewer.py`.

## 1) Install Blender

1) Download Blender from https://www.blender.org/download/
2) Install it (drag to Applications on macOS, run the installer on Windows,
   or use your package manager on Linux).
3) Launch Blender once.

## 2) Install the add-on in Blender

You need `laser_fan_addon.py`. If you want protobuf export, also include
`laserfan_pb2.py`.

Option A: CSV only (simplest)

1) Blender -> Edit -> Preferences -> Add-ons.
2) Click Install...
3) Select `laser_fan_addon.py`.
4) Enable the checkbox "Laser Fan Intersection Tool".
5) Restart Blender.

Option B: CSV + protobuf

1) Put `laser_fan_addon.py` and `laserfan_pb2.py` in the same folder
   (for example: `laser_fan_addon/`).
2) Zip that folder (so both files are inside the zip).
3) Blender -> Edit -> Preferences -> Add-ons -> Install...
4) Select the zip and enable the add-on.
5) Restart Blender.

## 3) Optional: Protobuf setup (for .pb export)

If you only need CSV, you can skip this section.

### A) Install protoc (protobuf compiler)

- macOS (Homebrew): `brew install protobuf`
- Ubuntu/Debian: `sudo apt-get install protobuf-compiler`
- Windows: download a release from
  https://github.com/protocolbuffers/protobuf/releases and add `protoc` to PATH.

### B) Generate `laserfan_pb2.py` (only if you do not already have it)

From this repo folder:

```bash
protoc --python_out=. laserfan.proto
```

### C) Install protobuf into Blender's Python

Blender uses its own Python, not your system Python.

1) In Blender: switch to the Scripting workspace, then run:

```python
import sys
print(sys.executable)
```

2) Copy the printed path and run (in Terminal/Command Prompt):

```bash
"<PATH_FROM_ABOVE>" -m pip install protobuf
```

## 4) Use the add-on

1) Open or create a Blender scene with a mesh to intersect.
2) Open the sidebar in the 3D Viewport (press `N`) and go to the "Laser Fan" tab.
3) Click "Create Laser Fan" or "Create Laser Stack".
4) Move/rotate the Laser Fan object to aim it. (Base direction and fan axis are
   fixed; use object transforms.) If rotations feel locked (gimbal lock, e.g.
   Y = 90 degrees and X and Z behave the same), use Delta Rotation in Object
   Properties > Transform.
5) Set geometry options:
   - Fan: `Fan Angle`
   - Stack: `Plane Offset`
   - `Plane Length` and `Plane Width`
6) In "Mesh Intersection", set `Target Mesh` to your mesh.
7) Set `Ray Length` (0 = auto) and `Ray Density` (higher = more points, slower).
8) Click "Compute Intersections".
9) Export:
   - "Export CSV" writes/appends to a .csv file.
   - "Export Protobuf" writes/appends to a .pb file (requires protobuf setup).
10) Use "Clear Points" or "Clear Laser Objects" as needed.

11) Optional: Pose Sweep (batch export):
   - Set Pitch/Roll/Yaw min/max/step and axis mapping.
   - Choose output folder, base name, and formats (CSV/PB).
   - Run "Pose Sweep" to export per-pose files and/or an aggregate sweep file.
   - Use "Use Delta Rotation" to choose delta vs normal rotation.
   - Per-pose filenames use `P+000R+000Y+000` (zero-padded degrees).

Note: exporting to the same CSV or PB file appends a new Reading each time.
Units: exports are in millimeters (mm). Conversion uses Blender's unit scale:
`scene.unit_settings.scale_length * 1000`. Files exported before this change are in meters.

## 5) CSV and protobuf structure (simple)

- Experiment = one file
- Reading = one export operation
- Multibeam = collection of planes (currently one multibeam per reading)
- LaserPlane = MINUS/CENTER/PLUS planes, each with world-space points
- Reading also includes laser origin (world space) and pose angles (deg).

## 5.1) World-to-plane matrix (simple explanation)

## 5.2) Laser origin (world space)

Each Reading also includes the laser origin position in world coordinates:

- CSV columns: `LaserOriginX`, `LaserOriginY`, `LaserOriginZ`
- Protobuf field: `laser_origin_world`

This is translation only and is exported separately from the `world_to_plane`
matrix so existing matrix-based workflows are unchanged.

## 5.3) Pose angles (degrees)

Pose sweep exports include the per-reading pitch/roll/yaw offsets (degrees):

- CSV columns: `PosePitch`, `PoseRoll`, `PoseYaw`
- Protobuf fields: `pose_pitch_deg`, `pose_roll_deg`, `pose_yaw_deg`



Each Reading includes a 4x4 transformation matrix called "world_to_plane".

- Purpose: convert a point from Blender world coordinates into the local
  coordinates of the center laser plane.
- Result: the center plane becomes the local XY plane and the axes line up with
  the laser rig:
  - X = W (fan axis / width direction)
  - Y = D (laser direction)
  - Z = N (plane normal)
- Format: row-major 4x4 matrix (16 numbers). It includes rotation + translation.

If a world point is `(x, y, z)`, the center-plane point is:

```
[W, D, N, 1]^T = world_to_plane * [x, y, z, 1]^T
```

Matrix entries in the CSV are labeled `M00` .. `M33`:

- `Mrc` means row r, column c of the 4x4 matrix (0-based indices).
- The matrix is row-major, so the first row is `M00 M01 M02 M03`,
  the second row is `M10 M11 M12 M13`, and so on.

Example layout:

```
| M00 M01 M02 M03 |
| M10 M11 M12 M13 |
| M20 M21 M22 M23 |
| M30 M31 M32 M33 |
```

What each part means (for this addon):

- Top-left 3x3 (`M00..M22`) = rotation/basis that maps world X/Y/Z into
  the plane axes (W, D, N).
- Last column (`M03, M13, M23`) = translation in millimeters; it shifts the origin
  so the laser fan origin maps to (0, 0, 0) in plane coordinates.
- Bottom row (`M30, M31, M32, M33`) = `[0, 0, 0, 1]` for a standard affine
  transform.

This is why `laser_fan_viewer.py` can show "center plane coordinates" for each
reading even when the rig is rotated in the Blender scene.

## 6) Inspect or plot exports

`laser_fan_viewer.py` works for both CSV and PB.

Install viewer dependencies (system Python):

```bash
python -m pip install -r requirements.txt
```

Print (no visualization):

```bash
python laser_fan_viewer.py /path/to/experiment.pb --mode print
```

Plot modes:

```bash
python laser_fan_viewer.py /path/to/experiment.pb --mode global
python laser_fan_viewer.py /path/to/experiment.pb --mode global-per-reading
python laser_fan_viewer.py /path/to/experiment.pb --mode center-per-reading
python laser_fan_viewer.py /path/to/experiment.pb --mode cylindrical-per-reading --dx 0 --dy 0
```

CSV works the same:

```bash
python laser_fan_viewer.py /path/to/points.csv --mode global
```

Save plots:

```bash
python laser_fan_viewer.py /path/to/experiment.pb --mode global --save plot.html
```

Progress viewer (animated across readings):

```bash
python laser_fan_progress_viewer.py /path/to/experiment.pb --space world
python laser_fan_progress_viewer.py /path/to/points.csv --space center --stride 2
```

## Troubleshooting

- "Protobuf module unavailable":
  - Make sure `laserfan_pb2.py` sits next to `laser_fan_addon.py` in the add-on folder.
  - Install `protobuf` into Blender's Python (see section 3C).
- "No intersection points":
  - Check that a mesh is selected as Target Mesh.
  - Increase `Plane Length`/`Plane Width` or `Ray Density`.
  - Move/rotate the Laser Fan so the planes intersect the mesh.
- "CSV header mismatch; not appending":
  - Delete or rename the old CSV if it has a different header.
