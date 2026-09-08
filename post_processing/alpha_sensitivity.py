#!/usr/bin/env python3
"""Compare fixed Alpha Shape radii on one consistently preprocessed point cloud."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, Iterable, List, Set

import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from motion_analysis import (
    PELVIS,
    _equal_3d_axes,
    alpha_shapes_3d,
    load_recording,
    pelvis_centered_coordinates,
    plot_alpha_shape,
    preprocess_quaternions,
    preprocess_positions,
    sample_bone_segments,
    sensor_y_down_plot_coordinates,
    voxel_downsample,
)


def boundary_statistics(faces: np.ndarray) -> Dict[str, float]:
    """Return connected-component statistics for the boundary triangle mesh."""
    vertex_faces: Dict[int, List[int]] = {}
    for face_index, face in enumerate(faces):
        for vertex in face:
            vertex_faces.setdefault(int(vertex), []).append(face_index)
    unseen: Set[int] = set(range(len(faces)))
    component_sizes: List[int] = []
    while unseen:
        stack = [unseen.pop()]
        size = 0
        while stack:
            face_index = stack.pop()
            size += 1
            neighbours: Set[int] = set()
            for vertex in faces[face_index]:
                neighbours.update(vertex_faces[int(vertex)])
            new_faces = neighbours & unseen
            unseen.difference_update(new_faces)
            stack.extend(new_faces)
        component_sizes.append(size)
    largest = max(component_sizes, default=0)
    return {
        "boundary_faces": int(len(faces)),
        "surface_components": int(len(component_sizes)),
        "largest_component_percent": largest / len(faces) * 100.0 if len(faces) else 0.0,
    }


def prepare_points(args: argparse.Namespace) -> tuple[np.ndarray, dict, int]:
    data = load_recording(args.input, args.body_id, args.analysis_duration_s)
    positions = preprocess_positions(
        data["positions"], data["confidence"], args.fps, args.min_confidence,
        args.cutoff_hz, args.filter_order, args.max_interpolation_gap_s,
        args.outlier_sigma,
    )
    if args.volume_frame == "body":
        orientations = preprocess_quaternions(
            data["orientations"], data["confidence"], args.fps,
            args.min_confidence, args.cutoff_hz, args.filter_order,
            args.max_interpolation_gap_s,
        )
        positions, _ = pelvis_centered_coordinates(positions, orientations[:, PELVIS])
    sampled_points = sample_bone_segments(positions, args.bone_sample_spacing_mm)
    points = voxel_downsample(sampled_points, args.voxel_mm, args.max_alpha_points)
    return points, data, int(len(sampled_points))


def plot_comparison(shapes: Iterable[dict], output_path: Path,
                    sensor_y_down: bool) -> None:
    shapes = list(shapes)
    figure = plt.figure(figsize=(15, 12))
    for index, shape in enumerate(shapes, 1):
        axis = figure.add_subplot(2, 2, index, projection="3d")
        points = shape["points"]
        display_points = sensor_y_down_plot_coordinates(points) if sensor_y_down else points
        faces = shape["faces"]
        surface = Poly3DCollection(display_points[faces], alpha=0.35, linewidths=0.12)
        surface.set_facecolor("#4c78a8")
        surface.set_edgecolor((0.20, 0.32, 0.45, 0.28))
        axis.add_collection3d(surface)
        _equal_3d_axes(axis, display_points)
        axis.set_title(
            f'{shape["alpha_radius_mm"]:.0f} mm | '
            f'{shape["volume_mm3"] / 1e9:.4f} m³ | '
            f'{shape["surface_components"]} components'
        )
        if sensor_y_down:
            axis.invert_zaxis()
            axis.set_xlabel("Sensor X / Right (mm)")
            axis.set_ylabel("Sensor Z / Forward (mm)")
            axis.set_zlabel("Sensor Y / Down (mm)")
        else:
            axis.set_xlabel("X (mm)")
            axis.set_ylabel("Y (mm)")
            axis.set_zlabel("Z (mm)")
        axis.view_init(elev=24, azim=-58)
    figure.suptitle("Alpha Shape radius sensitivity (same preprocessed point cloud)", fontsize=16)
    figure.tight_layout(rect=(0, 0, 1, 0.97))
    figure.savefig(output_path, dpi=180, bbox_inches="tight")
    plt.close(figure)


def plot_volume_curve(rows: List[dict], output_path: Path) -> None:
    ordered = sorted(rows, key=lambda row: row["alpha_radius_mm"])
    radii = np.asarray([row["alpha_radius_mm"] for row in ordered], dtype=float)
    volumes = np.asarray([row["volume_m3"] for row in ordered], dtype=float)
    figure, axis = plt.subplots(figsize=(9, 6))
    axis.plot(radii, volumes, color="#2166ac", marker="o", linewidth=2.2, markersize=7)
    for radius, volume in zip(radii, volumes):
        axis.annotate(f"{volume:.4f} m³", (radius, volume), xytext=(0, 9),
                      textcoords="offset points", ha="center")
    axis.set_xlabel("Alpha radius (mm)")
    axis.set_ylabel("Swept volume (m³)")
    axis.set_title("Swept volume vs. Alpha Shape radius")
    axis.set_xticks(radii)
    axis.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(output_path, dpi=180, bbox_inches="tight")
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare fixed Alpha Shape radii")
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", type=Path, default=Path("output/alpha_sensitivity"))
    parser.add_argument("--radii-mm", type=float, nargs="+", default=[80, 100, 120, 150])
    parser.add_argument("--body-id", type=int, default=None)
    parser.add_argument("--analysis-duration-s", type=float, default=180.0)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--min-confidence", type=int, choices=range(4), default=2)
    parser.add_argument("--cutoff-hz", type=float, default=3.0)
    parser.add_argument("--filter-order", type=int, default=4)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.20)
    parser.add_argument("--outlier-sigma", type=float, default=6.0)
    parser.add_argument("--volume-frame", choices=("world", "body"), default="world")
    parser.add_argument("--bone-sample-spacing-mm", type=float, default=30.0)
    parser.add_argument("--voxel-mm", type=float, default=30.0)
    parser.add_argument("--max-alpha-points", type=int, default=120000)
    args = parser.parse_args()
    if (any(radius <= 0 for radius in args.radii_mm) or args.analysis_duration_s <= 0
            or args.voxel_mm <= 0 or args.bone_sample_spacing_mm <= 0
            or args.max_alpha_points < 5):
        parser.error("radii, analysis duration, voxel size, and bone sample spacing must be "
                     "positive; max-alpha-points must be at least 5")

    args.output.mkdir(parents=True, exist_ok=True)
    points, data, sampled_point_count = prepare_points(args)
    shapes = alpha_shapes_3d(points, args.radii_mm)
    rows = []
    for radius, shape in zip(args.radii_mm, shapes):
        statistics = boundary_statistics(shape["faces"])
        shape.update(statistics)
        row = {
            "alpha_radius_mm": radius,
            "volume_m3": shape["volume_mm3"] / 1e9,
            "volume_change_percent": None,
            "kept_tetrahedra": shape["kept_tetrahedra"],
            **statistics,
        }
        if rows:
            previous = rows[-1]["volume_m3"]
            row["volume_change_percent"] = (row["volume_m3"] / previous - 1.0) * 100.0
        rows.append(row)
        plot_alpha_shape(shape, args.output / f"alpha_shape_{radius:g}mm.png",
                         sensor_y_down=args.volume_frame == "world")

    plot_comparison(shapes, args.output / "alpha_shape_comparison.png",
                    sensor_y_down=args.volume_frame == "world")
    plot_volume_curve(rows, args.output / "volume_alpha_curve.png")
    with (args.output / "alpha_shape_comparison.csv").open(
            "w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        "input_file": str(args.input.resolve()),
        "body_id": int(data["body_id"]),
        "body_selection_mode": data["selection_mode"],
        "source_body_ids": [int(value) for value in data["source_body_ids"]],
        "total_csv_frames": int(data["original_frame_count"]),
        "analysis_window_frames": int(data["analysis_frame_count"]),
        "recording_duration_s": float(data["original_recording_duration_s"]),
        "analysis_window_duration_s": float(data["analysis_window_duration_s"]),
        "analysis_window_start_offset_s": float(data["analysis_window_start_offset_s"]),
        "analysis_duration_limit_s": args.analysis_duration_s,
        "duration_trimmed": bool(data["duration_trimmed"]),
        "volume_frame": args.volume_frame,
        "bone_sample_spacing_mm": args.bone_sample_spacing_mm,
        "points_before_voxel_downsample": sampled_point_count,
        "voxel_mm": args.voxel_mm,
        "point_count": int(len(points)),
        "results": rows,
    }
    with (args.output / "alpha_shape_comparison.json").open("w", encoding="utf-8") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
