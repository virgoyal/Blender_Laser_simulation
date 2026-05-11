#!/usr/bin/env python3
import argparse
import os
import re
import sys
from typing import List

import plotly.graph_objects as go

from laser_fan_viewer import (
    detect_format,
    load_csv,
    load_pb,
    ordered_plane_names,
    world_to_plane_point,
)
PLANE_COLORS = {
    "CENTER": "#e74c3c",
    "PLUS": "#2ecc71",
    "MINUS": "#3498db",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Visualize scan progression across readings (CSV or PB)."
    )
    parser.add_argument(
        "input_path",
        help="Path to a .csv/.pb file or a directory of scans",
    )
    parser.add_argument(
        "--format",
        choices=["auto", "csv", "pb"],
        default="auto",
        help="Input format (default: auto-detect by extension)",
    )
    parser.add_argument(
        "--space",
        choices=["world", "center"],
        default="world",
        help="Coordinate space (world or center-plane)",
    )
    parser.add_argument(
        "--stride",
        type=int,
        default=1,
        help="Use every Nth reading (default: 1)",
    )
    parser.add_argument(
        "--save",
        dest="save_path",
        default="",
        help="Optional output path (plot.html or image file)",
    )
    return parser.parse_args()


def _transform_points(points, matrix, space):
    if space != "center" or matrix is None:
        return points
    return [world_to_plane_point(matrix, x, y, z) for x, y, z in points]


def _pose_label(reading):
    pose = reading.get("pose_angles_deg")
    if pose is None:
        return ""
    return f" P={pose[0]:.1f} R={pose[1]:.1f} Y={pose[2]:.1f}"


def _natural_key(name):
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", name)]


def _load_readings_from_dir(dir_path, fmt):
    ext = ".csv" if fmt == "csv" else ".pb"
    files = [
        os.path.join(dir_path, name)
        for name in os.listdir(dir_path)
        if name.lower().endswith(ext)
    ]
    files.sort(key=lambda p: _natural_key(os.path.basename(p)))
    readings = []
    idx = 0
    for file_path in files:
        file_readings = load_csv(file_path) if fmt == "csv" else load_pb(file_path)
        for reading in file_readings:
            reading["index"] = idx
            reading["label"] = os.path.basename(file_path)
            idx += 1
            readings.append(reading)
    return readings


def build_frames(readings, space):
    all_planes = set()
    for reading in readings:
        all_planes.update(reading.get("points_by_plane", {}).keys())
    plane_order = ordered_plane_names({p: [] for p in all_planes})

    frames = []
    for reading in readings:
        matrix = reading.get("matrix")
        points_by_plane = reading.get("points_by_plane", {})
        traces = []
        for plane in plane_order:
            points = points_by_plane.get(plane, [])
            points = _transform_points(points, matrix, space)
            xs = [p[0] for p in points]
            ys = [p[1] for p in points]
            zs = [p[2] for p in points]
            traces.append(
                go.Scatter3d(
                    x=xs,
                    y=ys,
                    z=zs,
                    mode="markers",
                    marker=dict(size=2, color=PLANE_COLORS.get(plane, "#888888")),
                    name=plane,
                    showlegend=False,
                )
            )

        origin = reading.get("laser_origin_world")
        if origin is not None:
            if space == "center" and matrix is not None:
                origin = world_to_plane_point(matrix, origin[0], origin[1], origin[2])
            traces.append(
                go.Scatter3d(
                    x=[origin[0]],
                    y=[origin[1]],
                    z=[origin[2]],
                    mode="markers",
                    marker=dict(size=4, color="#111111"),
                    name="Origin",
                    showlegend=False,
                )
            )

        label = reading.get("label")
        if label:
            frame_name = f"{label} ({reading.get('index', 0)})"
        else:
            frame_name = f"Reading {reading.get('index', 0)}"
        frames.append(go.Frame(data=traces, name=frame_name))
    return frames, plane_order


def build_figure(readings, space):
    frames, plane_order = build_frames(readings, space)
    if not frames:
        raise ValueError("No readings to visualize")

    fig = go.Figure(data=frames[0].data, frames=frames)

    steps = []
    for idx, frame in enumerate(frames):
        label = frame.name
        steps.append(
            {
                "method": "animate",
                "label": label,
                "args": [[frame.name], {"mode": "immediate", "frame": {"duration": 0}, "transition": {"duration": 0}}],
            }
        )

    fig.update_layout(
        title=frames[0].name,
        scene=dict(aspectmode="data"),
        updatemenus=[
            {
                "type": "buttons",
                "showactive": False,
                "buttons": [
                    {"label": "Play", "method": "animate", "args": [None]},
                    {"label": "Pause", "method": "animate", "args": [[None], {"mode": "immediate", "frame": {"duration": 0}, "transition": {"duration": 0}}]},
                ],
            }
        ],
        sliders=[
            {
                "steps": steps,
                "active": 0,
            }
        ],
    )

    # Update title per frame with pose info
    for frame, reading in zip(frames, readings):
        frame.layout = go.Layout(title=f"{frame.name}{_pose_label(reading)}")

    return fig


def main():
    args = parse_args()
    if os.path.isdir(args.input_path):
        if args.format == "auto":
            has_csv = any(name.lower().endswith(".csv") for name in os.listdir(args.input_path))
            has_pb = any(name.lower().endswith(".pb") for name in os.listdir(args.input_path))
            if has_csv and not has_pb:
                fmt = "csv"
            elif has_pb and not has_csv:
                fmt = "pb"
            elif has_csv and has_pb:
                raise ValueError("Directory contains both CSV and PB; specify --format")
            else:
                raise ValueError("Directory has no .csv or .pb files")
        else:
            fmt = args.format
        readings = _load_readings_from_dir(args.input_path, fmt)
    else:
        fmt = detect_format(args.input_path, args.format)
        if fmt == "csv":
            readings = load_csv(args.input_path)
        else:
            readings = load_pb(args.input_path)
        for idx, reading in enumerate(readings):
            reading.setdefault("index", idx)
            reading.setdefault("label", os.path.basename(args.input_path))

    if args.stride > 1:
        readings = readings[:: args.stride]

    fig = build_figure(readings, args.space)

    if args.save_path:
        _, ext = os.path.splitext(args.save_path)
        ext = ext.lower()
        if ext == ".html":
            fig.write_html(args.save_path)
        else:
            fig.write_image(args.save_path)
    else:
        fig.show()


if __name__ == "__main__":
    main()
