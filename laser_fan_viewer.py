#!/usr/bin/env python3
import argparse
import csv
import math
import os
import sys

PLANE_COLORS = {
    "CENTER": "#e74c3c",
    "PLUS": "#2ecc71",
    "MINUS": "#3498db",
}

PLANE_ORDER = ["MINUS", "CENTER", "PLUS"]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Read CSV or protobuf laser fan exports and visualize them."
    )
    parser.add_argument("input_path", help="Path to .csv or .pb file")
    parser.add_argument(
        "--format",
        choices=["auto", "csv", "pb"],
        default="auto",
        help="Input format (default: auto-detect by extension)",
    )
    parser.add_argument(
        "--mode",
        choices=[
            "global",
            "global-per-reading",
            "center-per-reading",
            "cylindrical-per-reading",
            "print",
        ],
        default="global",
        help="Output mode",
    )
    parser.add_argument("--dx", type=float, default=0.0, help="Cylindrical X offset")
    parser.add_argument("--dy", type=float, default=0.0, help="Cylindrical Y offset")
    parser.add_argument(
        "--save",
        dest="save_path",
        default="",
        help="Optional output path (e.g. plot.html or plot.png)",
    )
    return parser.parse_args()


def detect_format(input_path, fmt):
    if fmt != "auto":
        return fmt
    _, ext = os.path.splitext(input_path)
    ext = ext.lower()
    if ext == ".csv":
        return "csv"
    if ext == ".pb":
        return "pb"
    raise ValueError("Could not detect format; use --format csv or --format pb")


def matrix_from_row(row):
    matrix = []
    for r in range(4):
        row_vals = []
        for c in range(4):
            key = f"M{r}{c}"
            if key not in row:
                return None
            row_vals.append(float(row[key]))
        matrix.append(row_vals)
    return matrix


def matrix_close(a, b, tol=1e-6):
    if a is None or b is None:
        return False
    for r in range(4):
        for c in range(4):
            if abs(a[r][c] - b[r][c]) > tol:
                return False
    return True


def vec3_close(a, b, tol=1e-6):
    if a is None or b is None:
        return False
    return (
        abs(a[0] - b[0]) <= tol and
        abs(a[1] - b[1]) <= tol and
        abs(a[2] - b[2]) <= tol
    )

def mat4_mul_vec4(m, v):
    return [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2] + m[0][3] * v[3],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2] + m[1][3] * v[3],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2] + m[2][3] * v[3],
        m[3][0] * v[0] + m[3][1] * v[1] + m[3][2] * v[2] + m[3][3] * v[3],
    ]


def world_to_plane_point(matrix, x, y, z):
    p = mat4_mul_vec4(matrix, [x, y, z, 1.0])
    return (p[0], p[1], p[2])


def ordered_plane_names(points_by_plane):
    ordered = [p for p in PLANE_ORDER if p in points_by_plane]
    extras = sorted(p for p in points_by_plane if p not in PLANE_ORDER)
    return ordered + extras


def load_csv(path):
    readings = {}
    with open(path, newline="") as csvfile:
        reader = csv.DictReader(csvfile)
        if not reader.fieldnames:
            raise ValueError("CSV has no headers")

        fieldnames = reader.fieldnames
        has_reading_index = "ReadingIndex" in fieldnames
        has_rig_type = "RigType" in fieldnames
        has_plane = "Plane" in fieldnames
        has_matrix = all(f"M{r}{c}" in fieldnames for r in range(4) for c in range(4))
        has_laser_origin = (
            "LaserOriginX" in fieldnames and
            "LaserOriginY" in fieldnames and
            "LaserOriginZ" in fieldnames
        )
        has_pose = (
            "PosePitch" in fieldnames and
            "PoseRoll" in fieldnames and
            "PoseYaw" in fieldnames
        )

        for row in reader:
            try:
                x = float(row["X"])
                y = float(row["Y"])
                z = float(row["Z"])
            except KeyError as exc:
                raise KeyError("CSV missing X/Y/Z columns") from exc

            reading_index = 0
            if has_reading_index:
                try:
                    reading_index = int(row.get("ReadingIndex", 0))
                except (TypeError, ValueError):
                    reading_index = 0

            rig_type = "UNKNOWN"
            if has_rig_type:
                rig_type = row.get("RigType", "UNKNOWN") or "UNKNOWN"

            plane = "UNKNOWN"
            if has_plane:
                plane = row.get("Plane", "UNKNOWN") or "UNKNOWN"

            matrix = matrix_from_row(row) if has_matrix else None
            laser_origin = None
            if has_laser_origin:
                laser_origin = (
                    float(row["LaserOriginX"]),
                    float(row["LaserOriginY"]),
                    float(row["LaserOriginZ"]),
                )
            pose_angles = None
            if has_pose:
                pose_angles = (
                    float(row["PosePitch"]),
                    float(row["PoseRoll"]),
                    float(row["PoseYaw"]),
                )

            reading = readings.get(reading_index)
            if reading is None:
                reading = {
                    "index": reading_index,
                    "rig_type": rig_type,
                    "matrix": matrix,
                    "points_by_plane": {},
                    "laser_origin_world": laser_origin,
                    "pose_angles_deg": pose_angles,
                }
                readings[reading_index] = reading
            else:
                if reading["rig_type"] == "UNKNOWN" and rig_type != "UNKNOWN":
                    reading["rig_type"] = rig_type
                if matrix is not None:
                    if reading["matrix"] is None:
                        reading["matrix"] = matrix
                    elif not matrix_close(reading["matrix"], matrix):
                        print(
                            f"Warning: reading {reading_index} has mixed matrices; "
                            "using the first one.",
                            file=sys.stderr,
                        )

                if laser_origin is not None:
                    if reading["laser_origin_world"] is None:
                        reading["laser_origin_world"] = laser_origin
                    elif not vec3_close(reading["laser_origin_world"], laser_origin):
                        print(
                            f"Warning: reading {reading_index} has mixed laser origins; "
                            "using the first one.",
                            file=sys.stderr,
                        )

                if pose_angles is not None:
                    if reading["pose_angles_deg"] is None:
                        reading["pose_angles_deg"] = pose_angles
                    elif not vec3_close(reading["pose_angles_deg"], pose_angles):
                        print(
                            f"Warning: reading {reading_index} has mixed pose angles; "
                            "using the first one.",
                            file=sys.stderr,
                        )

            reading["points_by_plane"].setdefault(plane, []).append((x, y, z))

    return [readings[k] for k in sorted(readings.keys())]


def _rig_type_name(pb2_module, reading):
    if not hasattr(pb2_module, "LaserRigType"):
        return "UNKNOWN"
    try:
        return pb2_module.LaserRigType.Name(reading.rig_type)
    except Exception:
        return str(reading.rig_type)


def load_pb(path):
    try:
        import laserfan_pb2
    except Exception as exc:
        raise ImportError("laserfan_pb2.py not found or protobuf missing") from exc

    exp = laserfan_pb2.Experiment()
    with open(path, "rb") as f:
        exp.ParseFromString(f.read())

    readings = []
    for idx, reading in enumerate(exp.readings):
        points_by_plane = {}
        for plane in reading.multibeam.planes:
            try:
                plane_name = laserfan_pb2.LaserType.Name(plane.type)
            except Exception:
                plane_name = str(plane.type)
            points_by_plane.setdefault(plane_name, [])
            for p in plane.points_world:
                points_by_plane[plane_name].append((p.x, p.y, p.z))

        matrix = None
        matrix_values = list(reading.world_to_plane.m)
        if matrix_values:
            if len(matrix_values) != 16:
                print(
                    f"Warning: reading {idx} has unexpected matrix size {len(matrix_values)}",
                    file=sys.stderr,
                )
            else:
                matrix = [
                    matrix_values[0:4],
                    matrix_values[4:8],
                    matrix_values[8:12],
                    matrix_values[12:16],
                ]

        readings.append(
            {
                "index": idx,
                "rig_type": _rig_type_name(laserfan_pb2, reading),
                "matrix": matrix,
                "points_by_plane": points_by_plane,
            }
        )

    return readings


def print_summary(readings):
    print("Units: mm")
    print("Number of readings:", len(readings))
    for reading in readings:
        print(f"\nReading {reading['index']}")
        print("  Rig type:", reading.get("rig_type", "UNKNOWN"))
        laser_origin = reading.get("laser_origin_world")
        if laser_origin is not None:
            print(f"  Laser origin (world): {laser_origin}")
        pose_angles = reading.get("pose_angles_deg")
        if pose_angles is not None:
            print(f"  Pose angles (deg): {pose_angles}")
        points_by_plane = reading.get("points_by_plane", {})
        nonempty_planes = [p for p in ordered_plane_names(points_by_plane) if points_by_plane[p]]
        print("  Planes:", len(nonempty_planes))
        for plane in nonempty_planes:
            points = points_by_plane[plane]
            print(f"   {plane} points: {len(points)}")
            for point in points:
                print("     ", f"({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f})")

        print("  World->Plane matrix:")
        matrix = reading.get("matrix")
        if matrix is None:
            print("   N/A")
        else:
            for row in matrix:
                print("   ", row)


def import_plotly():
    try:
        import plotly.graph_objects as go
    except ImportError:
        print(
            "Error: plotly is required for visualization. Install with "
            "`pip install plotly`.",
            file=sys.stderr,
        )
        raise SystemExit(1)
    return go


def build_output_path(base_path, suffix):
    if not base_path:
        return ""
    root, ext = os.path.splitext(base_path)
    if not ext:
        ext = ".html"
        root = base_path
    if suffix:
        return f"{root}_{suffix}{ext}"
    return f"{root}{ext}"


def write_figure(fig, output_path):
    if output_path.lower().endswith(".html"):
        fig.write_html(output_path)
        return
    try:
        fig.write_image(output_path)
    except ValueError:
        print(
            "Error: image export requires kaleido. Try --save output.html instead.",
            file=sys.stderr,
        )
        raise SystemExit(1)


def render_figures(figures, save_path):
    if not save_path:
        for _, fig in figures:
            fig.show()
        return

    if len(figures) == 1:
        output_path = build_output_path(save_path, "")
        write_figure(figures[0][1], output_path)
        print(f"Wrote {output_path}")
        return

    for suffix, fig in figures:
        output_path = build_output_path(save_path, suffix)
        write_figure(fig, output_path)
        print(f"Wrote {output_path}")


def plot_points_3d(points_by_plane, title, x_label="X (mm)", y_label="Y (mm)", z_label="Z (mm)"):
    go = import_plotly()
    fig = go.Figure()
    for plane in ordered_plane_names(points_by_plane):
        points = points_by_plane[plane]
        if not points:
            continue
        xs, ys, zs = zip(*points)
        fig.add_trace(
            go.Scatter3d(
                x=xs,
                y=ys,
                z=zs,
                mode="markers",
                marker=dict(size=3, color=PLANE_COLORS.get(plane, "#555555"), opacity=0.8),
                name=plane,
            )
        )
    fig.update_layout(
        title=title,
        scene=dict(
            aspectmode="data",
            xaxis_title=x_label,
            yaxis_title=y_label,
            zaxis_title=z_label,
        ),
        legend=dict(orientation="h", y=1.05, x=0.0),
    )
    return fig


def plot_points_cylindrical(points_by_plane, title, dx=0.0, dy=0.0):
    go = import_plotly()
    fig = go.Figure()
    for plane in ordered_plane_names(points_by_plane):
        points = points_by_plane[plane]
        if not points:
            continue
        rs = []
        zs = []
        for x, y, z in points:
            r = math.hypot(x + dx, y + dy)
            rs.append(r)
            zs.append(z)
        fig.add_trace(
            go.Scatter(
                x=rs,
                y=zs,
                mode="markers",
                marker=dict(size=4, color=PLANE_COLORS.get(plane, "#555555")),
                name=plane,
            )
        )
    fig.update_layout(
        title=title,
        xaxis=dict(title="R (mm)", scaleanchor="y", scaleratio=1),
        yaxis=dict(title="Z (mm)"),
        margin=dict(l=10, r=10, t=40, b=10),
    )
    return fig


def combine_points(readings):
    combined = {}
    for reading in readings:
        for plane, points in reading.get("points_by_plane", {}).items():
            combined.setdefault(plane, []).extend(points)
    return combined


def center_plane_points(reading):
    matrix = reading.get("matrix")
    if matrix is None:
        return None
    points_by_plane = {}
    for plane, points in reading.get("points_by_plane", {}).items():
        if not points:
            continue
        transformed = []
        for x, y, z in points:
            transformed.append(world_to_plane_point(matrix, x, y, z))
        points_by_plane[plane] = transformed
    return points_by_plane


def main():
    args = parse_args()

    try:
        fmt = detect_format(args.input_path, args.format)
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    try:
        if fmt == "csv":
            readings = load_csv(args.input_path)
        else:
            readings = load_pb(args.input_path)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    if args.mode == "print":
        print_summary(readings)
        return 0

    figures = []
    if args.mode == "global":
        points_by_plane = combine_points(readings)
        fig = plot_points_3d(points_by_plane, "All Readings (World Coordinates)")
        figures.append(("", fig))
    elif args.mode == "global-per-reading":
        for reading in readings:
            title = f"Reading {reading['index']} (World Coordinates) - Rig type: {reading['rig_type']}"
            fig = plot_points_3d(reading.get("points_by_plane", {}), title)
            figures.append((f"reading_{reading['index']}", fig))
    elif args.mode == "center-per-reading":
        for reading in readings:
            points_by_plane = center_plane_points(reading)
            if points_by_plane is None:
                print(
                    f"Warning: skipping reading {reading['index']} (missing matrix)",
                    file=sys.stderr,
                )
                continue
            title = (
                f"Reading {reading['index']} (Center Plane Coordinates) "
                f"- Rig type: {reading['rig_type']}"
            )
            fig = plot_points_3d(
                points_by_plane,
                title,
                x_label="W (mm)",
                y_label="D (mm)",
                z_label="N (mm)",
            )
            figures.append((f"reading_{reading['index']}", fig))
    elif args.mode == "cylindrical-per-reading":
        for reading in readings:
            title = (
                f"Reading {reading['index']} (Cylindrical Coordinates) "
                f"- Rig type: {reading['rig_type']} - dx={args.dx}, dy={args.dy}"
            )
            fig = plot_points_cylindrical(
                reading.get("points_by_plane", {}), title, dx=args.dx, dy=args.dy
            )
            figures.append((f"reading_{reading['index']}", fig))
    else:
        print(f"Error: unknown mode {args.mode}", file=sys.stderr)
        return 1

    if not figures:
        print("Error: no plots generated (empty data?)", file=sys.stderr)
        return 1

    render_figures(figures, args.save_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
