#!/usr/bin/env python3
"""Femto Bolt skeleton CSV motion analysis.

The input CSV keeps one JSON body array per tracking frame. This module selects
one body, rejects unreliable/outlier samples, performs zero-phase Butterworth
filtering, computes the requested eight indicators, and writes plots plus compact
CSV/JSON summaries.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
from scipy.signal import butter, sosfiltfilt
from scipy.spatial import Delaunay, cKDTree

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection


JOINT_NAMES = [
    "PELVIS", "SPINE_NAVEL", "SPINE_CHEST", "NECK",
    "CLAVICLE_LEFT", "SHOULDER_LEFT", "ELBOW_LEFT", "WRIST_LEFT",
    "HAND_LEFT", "HANDTIP_LEFT", "THUMB_LEFT", "CLAVICLE_RIGHT",
    "SHOULDER_RIGHT", "ELBOW_RIGHT", "WRIST_RIGHT", "HAND_RIGHT",
    "HANDTIP_RIGHT", "THUMB_RIGHT", "HIP_LEFT", "KNEE_LEFT",
    "ANKLE_LEFT", "FOOT_LEFT", "HIP_RIGHT", "KNEE_RIGHT",
    "ANKLE_RIGHT", "FOOT_RIGHT", "HEAD", "NOSE",
    "EYE_LEFT", "EAR_LEFT", "EYE_RIGHT", "EAR_RIGHT",
]
PELVIS = 0
SPINE_CHEST = 2
NECK = 3
SHOULDER_LEFT, ELBOW_LEFT, WRIST_LEFT = 5, 6, 7
SHOULDER_RIGHT, ELBOW_RIGHT, WRIST_RIGHT = 12, 13, 14
HIP_LEFT, KNEE_LEFT, ANKLE_LEFT = 18, 19, 20
HIP_RIGHT, KNEE_RIGHT, ANKLE_RIGHT = 22, 23, 24
HEAD = 26

UPPER_JOINTS = [WRIST_LEFT, WRIST_RIGHT, ELBOW_LEFT, ELBOW_RIGHT,
                SHOULDER_LEFT, SHOULDER_RIGHT, HEAD, NECK, SPINE_CHEST]
LOWER_JOINTS = [ANKLE_LEFT, ANKLE_RIGHT, KNEE_LEFT, KNEE_RIGHT,
                HIP_LEFT, HIP_RIGHT]
UPPER_SKELETON_JOINTS = [
    SPINE_CHEST, NECK, 4, SHOULDER_LEFT, ELBOW_LEFT, WRIST_LEFT,
    11, SHOULDER_RIGHT, ELBOW_RIGHT, WRIST_RIGHT, HEAD,
]
LOWER_SKELETON_JOINTS = [
    PELVIS, HIP_LEFT, KNEE_LEFT, ANKLE_LEFT,
    HIP_RIGHT, KNEE_RIGHT, ANKLE_RIGHT,
]
PARENT_JOINT_IDS = [
    -1, 0, 1, 2, 2, 4, 5, 6, 7, 8, 7, 2, 11, 12, 13, 14,
    15, 14, 0, 18, 19, 20, 0, 22, 23, 24, 3, 26, 27, 28, 27, 30,
]


def _body_identifier(body: dict) -> int:
    return int(body["id"])


def _body_pelvis_position(body: dict) -> Optional[np.ndarray]:
    pelvis = next((joint for joint in body.get("joints", [])
                   if int(joint.get("id", -1)) == PELVIS), None)
    if pelvis is None:
        return None
    position = np.asarray([
        _number_or_nan(pelvis.get("x_mm")),
        _number_or_nan(pelvis.get("y_mm")),
        _number_or_nan(pelvis.get("z_mm")),
    ])
    return position if np.all(np.isfinite(position)) else None


def _body_confidence_rank(body: dict) -> Tuple[int, float]:
    confidence = np.asarray([
        int(joint.get("confidence", -1)) for joint in body.get("joints", [])
    ], dtype=float)
    confidence = confidence[confidence >= 0]
    if not len(confidence):
        return 0, -1.0
    return int(np.sum(confidence >= 2)), float(np.mean(confidence))


def _select_single_person_body(candidates: Sequence[dict],
                               previous_pelvis: Optional[np.ndarray],
                               body_counts: Dict[int, int]) -> dict:
    """Select one logical subject when the SDK emits multiple bodies in a frame."""
    if len(candidates) == 1:
        return candidates[0]
    if previous_pelvis is not None:
        ranked = []
        for candidate in candidates:
            pelvis = _body_pelvis_position(candidate)
            confident_joint_count, mean_confidence = _body_confidence_rank(candidate)
            distance = (float(np.linalg.norm(pelvis - previous_pelvis))
                        if pelvis is not None else float("inf"))
            ranked.append((distance, -confident_joint_count, -mean_confidence,
                           -body_counts.get(_body_identifier(candidate), 0), candidate))
        finite = [item for item in ranked if math.isfinite(item[0])]
        if finite:
            return min(finite, key=lambda item: item[:-1])[-1]
    return max(candidates, key=lambda candidate: (
        *_body_confidence_rank(candidate),
        body_counts.get(_body_identifier(candidate), 0),
        -_body_identifier(candidate),
    ))


def load_recording(path: Path, body_id: Optional[int] = None,
                   analysis_duration_s: float = 180.0) -> Dict[str, object]:
    timestamps_us: List[int] = []
    unix_ms: List[int] = []
    frame_bodies: List[List[dict]] = []
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        required = {"device_timestamp_us", "unix_timestamp_ms", "bodies_json"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError("CSV header must contain device_timestamp_us, unix_timestamp_ms, bodies_json")
        for row_number, row in enumerate(reader, 2):
            try:
                bodies = json.loads(row["bodies_json"])
                timestamps_us.append(int(row["device_timestamp_us"]))
                unix_ms.append(int(row["unix_timestamp_ms"]))
            except (ValueError, TypeError, json.JSONDecodeError) as error:
                raise ValueError(f"Invalid CSV row {row_number}: {error}") from error
            frame_bodies.append(bodies)
    if not timestamps_us:
        raise ValueError("CSV contains no frames")
    if analysis_duration_s <= 0:
        raise ValueError("Analysis duration must be positive")

    all_timestamps = np.asarray(timestamps_us, dtype=np.int64)
    if np.any(np.diff(all_timestamps) < 0):
        raise ValueError("Device timestamps must be monotonically non-decreasing")
    original_frame_count = len(timestamps_us)
    original_recording_duration_s = float(
        (all_timestamps[-1] - all_timestamps[0]) / 1_000_000.0)
    all_body_counts: Dict[int, int] = {}
    for bodies in frame_bodies:
        for body in bodies:
            identifier = _body_identifier(body)
            all_body_counts[identifier] = all_body_counts.get(identifier, 0) + 1

    analysis_start_index = 0
    if original_recording_duration_s > analysis_duration_s:
        cutoff_us = all_timestamps[-1] - int(round(analysis_duration_s * 1_000_000.0))
        analysis_start_index = int(np.searchsorted(all_timestamps, cutoff_us, side="left"))
        timestamps_us = timestamps_us[analysis_start_index:]
        unix_ms = unix_ms[analysis_start_index:]
        frame_bodies = frame_bodies[analysis_start_index:]

    body_counts: Dict[int, int] = {}
    for bodies in frame_bodies:
        for body in bodies:
            identifier = _body_identifier(body)
            body_counts[identifier] = body_counts.get(identifier, 0) + 1
    if not body_counts:
        raise ValueError("Analysis window contains no tracked bodies")
    if body_id is not None and body_id not in body_counts:
        raise ValueError(f"Body ID {body_id} is not present; available IDs: {sorted(body_counts)}")

    selection_mode = "fixed_body_id" if body_id is not None else "merged_single_person"
    selected_bodies: List[Optional[dict]] = []
    selected_ids_per_frame = np.full(len(frame_bodies), -1, dtype=np.int64)
    selected_counts: Dict[int, int] = {}
    body_id_switches: List[dict] = []
    previous_pelvis: Optional[np.ndarray] = None
    previous_source_id: Optional[int] = None
    for frame_index, bodies in enumerate(frame_bodies):
        if body_id is not None:
            selected = next((candidate for candidate in bodies
                             if _body_identifier(candidate) == body_id), None)
        else:
            selected = (_select_single_person_body(bodies, previous_pelvis, body_counts)
                        if bodies else None)
        selected_bodies.append(selected)
        if selected is None:
            continue
        source_id = _body_identifier(selected)
        selected_ids_per_frame[frame_index] = source_id
        selected_counts[source_id] = selected_counts.get(source_id, 0) + 1
        if previous_source_id is not None and source_id != previous_source_id:
            body_id_switches.append({
                "frame_index": analysis_start_index + frame_index,
                "analysis_frame_index": frame_index,
                "device_timestamp_us": timestamps_us[frame_index],
                "from_id": previous_source_id,
                "to_id": source_id,
            })
        previous_source_id = source_id
        pelvis = _body_pelvis_position(selected)
        if pelvis is not None:
            previous_pelvis = pelvis

    primary_source_id = max(selected_counts, key=selected_counts.get)

    frame_count = len(timestamps_us)
    positions = np.full((frame_count, 32, 3), np.nan, dtype=float)
    orientations = np.full((frame_count, 32, 4), np.nan, dtype=float)
    confidence = np.full((frame_count, 32), -1, dtype=np.int8)
    for frame_index, body in enumerate(selected_bodies):
        if body is None:
            continue
        joints = body.get("joints", [])
        if len(joints) != 32:
            raise ValueError(
                f"Frame {analysis_start_index + frame_index} body {_body_identifier(body)} has "
                f"{len(joints)} joints instead of 32")
        for joint in joints:
            joint_id = int(joint["id"])
            if not 0 <= joint_id < 32:
                raise ValueError(
                    f"Invalid joint ID {joint_id} in frame {analysis_start_index + frame_index}")
            positions[frame_index, joint_id] = [
                _number_or_nan(joint.get("x_mm")),
                _number_or_nan(joint.get("y_mm")),
                _number_or_nan(joint.get("z_mm")),
            ]
            orientations[frame_index, joint_id] = [
                _number_or_nan(joint.get("orientation_w")),
                _number_or_nan(joint.get("orientation_x")),
                _number_or_nan(joint.get("orientation_y")),
                _number_or_nan(joint.get("orientation_z")),
            ]
            confidence[frame_index, joint_id] = int(joint.get("confidence", -1))
    timestamps_us_array = np.asarray(timestamps_us, dtype=np.int64)
    analysis_window_duration_s = float(
        (timestamps_us_array[-1] - timestamps_us_array[0]) / 1_000_000.0)
    return {
        "body_id": np.asarray(primary_source_id),
        "selection_mode": selection_mode,
        "requested_body_id": body_id,
        "source_body_ids": np.asarray(sorted(selected_counts), dtype=np.int64),
        "selected_body_counts": selected_counts,
        "selected_body_ids_per_frame": selected_ids_per_frame,
        "body_id_switches": body_id_switches,
        "multi_body_frame_count": sum(len(bodies) > 1 for bodies in frame_bodies),
        "available_body_ids": np.asarray(sorted(body_counts), dtype=np.int64),
        "all_file_body_ids": np.asarray(sorted(all_body_counts), dtype=np.int64),
        "body_counts": body_counts,
        "original_frame_count": original_frame_count,
        "analysis_frame_count": len(timestamps_us),
        "original_recording_duration_s": original_recording_duration_s,
        "analysis_window_duration_s": analysis_window_duration_s,
        "analysis_window_start_offset_s": float(
            (timestamps_us_array[0] - all_timestamps[0]) / 1_000_000.0),
        "analysis_duration_limit_s": float(analysis_duration_s),
        "duration_trimmed": analysis_start_index > 0,
        "analysis_start_frame_index": analysis_start_index,
        "timestamps_us": timestamps_us_array,
        "time_s": (timestamps_us_array - timestamps_us_array[0]) / 1_000_000.0,
        "unix_ms": np.asarray(unix_ms, dtype=np.int64),
        "positions": positions,
        "orientations": orientations,
        "confidence": confidence,
    }


def _number_or_nan(value: object) -> float:
    if value is None:
        return float("nan")
    number = float(value)
    return number if math.isfinite(number) else float("nan")


def interpolate_short_gaps(values: np.ndarray, maximum_gap: int) -> np.ndarray:
    result = values.astype(float, copy=True)
    finite = np.isfinite(result)
    index = 0
    while index < len(result):
        if finite[index]:
            index += 1
            continue
        start = index
        while index < len(result) and not finite[index]:
            index += 1
        end = index
        gap = end - start
        if start > 0 and end < len(result) and gap <= maximum_gap:
            result[start:end] = np.linspace(result[start - 1], result[end], gap + 2)[1:-1]
            finite[start:end] = True
    return result


def _contiguous_runs(mask: np.ndarray) -> Iterable[Tuple[int, int]]:
    padded = np.r_[False, mask, False]
    changes = np.flatnonzero(padded[1:] != padded[:-1])
    for start, end in changes.reshape(-1, 2):
        yield int(start), int(end)


def remove_position_outliers(values: np.ndarray, window: int, sigma: float) -> np.ndarray:
    result = values.copy()
    half = max(1, window // 2)
    center = np.full_like(result, np.nan)
    for frame in range(len(result)):
        segment = result[max(0, frame - half): min(len(result), frame + half + 1)]
        for coordinate in range(result.shape[1]):
            finite_values = segment[np.isfinite(segment[:, coordinate]), coordinate]
            if finite_values.size:
                center[frame, coordinate] = np.median(finite_values)
    residual = np.linalg.norm(result - center, axis=1)
    finite = np.isfinite(residual)
    if finite.sum() < 5:
        return result
    median = np.nanmedian(residual)
    mad = np.nanmedian(np.abs(residual - median))
    threshold = max(50.0, median + sigma * max(1.4826 * mad, 1.0))
    result[residual > threshold] = np.nan
    return result


def butterworth_filter(values: np.ndarray, fps: float, cutoff_hz: float,
                       order: int, maximum_gap: int) -> np.ndarray:
    if cutoff_hz <= 0 or cutoff_hz >= fps / 2:
        raise ValueError(f"Butterworth cutoff must be between 0 and Nyquist ({fps / 2:.3f} Hz)")
    result = values.astype(float, copy=True)
    sos = butter(order, cutoff_hz, btype="low", fs=fps, output="sos")
    for coordinate in range(result.shape[1]):
        result[:, coordinate] = interpolate_short_gaps(result[:, coordinate], maximum_gap)
    valid = np.all(np.isfinite(result), axis=1)
    for start, end in _contiguous_runs(valid):
        if end - start < max(12, order * 4 + 1):
            continue
        try:
            result[start:end] = sosfiltfilt(sos, result[start:end], axis=0)
        except ValueError:
            pass
    return result


def preprocess_positions(positions: np.ndarray, confidence: np.ndarray, fps: float,
                         minimum_confidence: int, cutoff_hz: float, order: int,
                         maximum_gap_s: float, outlier_sigma: float) -> np.ndarray:
    result = positions.astype(float, copy=True)
    result[confidence < minimum_confidence] = np.nan
    maximum_gap = max(0, int(round(maximum_gap_s * fps)))
    for joint in range(result.shape[1]):
        result[:, joint] = remove_position_outliers(result[:, joint], 7, outlier_sigma)
        result[:, joint] = butterworth_filter(
            result[:, joint], fps, cutoff_hz, order, maximum_gap)
    return result


def preprocess_quaternions(orientations: np.ndarray, confidence: np.ndarray, fps: float,
                           minimum_confidence: int, cutoff_hz: float, order: int,
                           maximum_gap_s: float) -> np.ndarray:
    result = orientations.astype(float, copy=True)
    result[confidence < minimum_confidence] = np.nan
    maximum_gap = max(0, int(round(maximum_gap_s * fps)))
    for joint in range(result.shape[1]):
        values = result[:, joint]
        previous: Optional[np.ndarray] = None
        for frame in range(len(values)):
            if not np.all(np.isfinite(values[frame])):
                continue
            norm = np.linalg.norm(values[frame])
            if norm < 1e-9:
                values[frame] = np.nan
                continue
            values[frame] /= norm
            if previous is not None and np.dot(previous, values[frame]) < 0:
                values[frame] *= -1
            previous = values[frame].copy()
        values = butterworth_filter(values, fps, cutoff_hz, order, maximum_gap)
        norms = np.linalg.norm(values, axis=1)
        good = np.all(np.isfinite(values), axis=1) & (norms > 1e-9)
        values[good] /= norms[good, None]
        values[~good] = np.nan
        result[:, joint] = values
    return result


def quaternion_rotation_matrix(quaternion: np.ndarray) -> Optional[np.ndarray]:
    if not np.all(np.isfinite(quaternion)):
        return None
    norm = np.linalg.norm(quaternion)
    if norm < 1e-9:
        return None
    w, x, y, z = quaternion / norm
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pelvis_centered_coordinates(positions: np.ndarray, pelvis_orientations: np.ndarray,
                                rotate_axes: bool = True) -> Tuple[np.ndarray, int]:
    result = np.full_like(positions, np.nan)
    fallback_frames = 0
    for frame in range(len(positions)):
        pelvis = positions[frame, PELVIS]
        if not np.all(np.isfinite(pelvis)):
            continue
        delta = positions[frame] - pelvis
        if not rotate_axes:
            result[frame] = delta
            continue
        rotation = quaternion_rotation_matrix(pelvis_orientations[frame])
        if rotation is None:
            result[frame] = delta
            fallback_frames += 1
        else:
            result[frame] = delta @ rotation
    return result, fallback_frames


def summed_path_length(points: np.ndarray, time_s: np.ndarray,
                       maximum_step_s: float) -> float:
    if points.ndim == 2:
        points = points[:, None, :]
    delta = points[1:] - points[:-1]
    valid = np.all(np.isfinite(delta), axis=2)
    valid &= (np.diff(time_s) <= maximum_step_s)[:, None]
    distances = np.linalg.norm(delta, axis=2)
    return float(np.sum(distances[valid]))


def _mdl_log2_length(value: float) -> float:
    """Encode a millimetre distance with the 1 mm precision used by MDL."""
    return math.log2(max(float(value), 1.0))


def _point_line_distance_2d(point: np.ndarray, start: np.ndarray,
                            end: np.ndarray) -> float:
    direction = end - start
    length = float(np.linalg.norm(direction))
    if length < 1e-9:
        return float(np.linalg.norm(point - start))
    offset = point - start
    cross_product = direction[0] * offset[1] - direction[1] * offset[0]
    return abs(float(cross_product)) / length


def _mdl_partition_cost(points: np.ndarray, start_index: int,
                        end_index: int) -> float:
    hypothesis_start = points[start_index]
    hypothesis_end = points[end_index]
    hypothesis = hypothesis_end - hypothesis_start
    hypothesis_length = float(np.linalg.norm(hypothesis))
    cost = _mdl_log2_length(hypothesis_length)
    if hypothesis_length < 1e-9:
        return float("inf")
    for index in range(start_index, end_index):
        segment_start = points[index]
        segment_end = points[index + 1]
        segment = segment_end - segment_start
        segment_length = float(np.linalg.norm(segment))
        perpendicular = (
            _point_line_distance_2d(segment_start, hypothesis_start, hypothesis_end)
            + _point_line_distance_2d(segment_end, hypothesis_start, hypothesis_end)
        ) / 2.0
        if segment_length < 1e-9:
            angle_distance = 0.0
        else:
            cosine = float(np.clip(
                np.dot(hypothesis, segment) / (hypothesis_length * segment_length), -1.0, 1.0))
            sine = math.sqrt(max(0.0, 1.0 - cosine * cosine))
            angle_distance = segment_length if cosine < 0.0 else segment_length * sine
        cost += _mdl_log2_length(perpendicular) + _mdl_log2_length(angle_distance)
    return cost


def _mdl_no_partition_cost(points: np.ndarray, start_index: int,
                           end_index: int) -> float:
    return sum(_mdl_log2_length(np.linalg.norm(points[index + 1] - points[index]))
               for index in range(start_index, end_index))


def extract_mdl_characteristic_indices(points: np.ndarray,
                                       mdl_advantage: float = 0.0) -> np.ndarray:
    """Extract characteristic points using the approximate TRACLUS MDL rule."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("MDL trajectory points must have shape (n, 2)")
    if len(points) <= 2:
        return np.arange(len(points), dtype=np.int64)
    characteristic = [0]
    start = 0
    length = 1
    while start + length < len(points):
        current = start + length
        if current - start < 2:
            length += 1
            continue
        partitioned = _mdl_partition_cost(points, start, current)
        unpartitioned = _mdl_no_partition_cost(points, start, current)
        if partitioned > unpartitioned + mdl_advantage:
            partition = current - 1
            if partition > characteristic[-1]:
                characteristic.append(partition)
            start = partition
            length = 1
        else:
            length += 1
    if characteristic[-1] != len(points) - 1:
        characteristic.append(len(points) - 1)
    return np.asarray(characteristic, dtype=np.int64)


def _continuous_valid_runs(points: np.ndarray, time_s: np.ndarray,
                           maximum_step_s: float) -> List[np.ndarray]:
    valid_indices = np.flatnonzero(np.all(np.isfinite(points), axis=1))
    if not len(valid_indices):
        return []
    runs: List[List[int]] = [[int(valid_indices[0])]]
    for index in valid_indices[1:]:
        previous = runs[-1][-1]
        if index == previous + 1 and 0.0 < time_s[index] - time_s[previous] <= maximum_step_s:
            runs[-1].append(int(index))
        else:
            runs.append([int(index)])
    return [np.asarray(run, dtype=np.int64) for run in runs]


def calculate_trajectory_complexity(pelvis: np.ndarray, time_s: np.ndarray,
                                    maximum_step_s: float,
                                    mdl_advantage: float = 0.0) -> Dict[str, object]:
    """Calculate MDL-segment complexity of the pelvis X-Z projection."""
    projection = np.asarray(pelvis, dtype=float)[:, [0, 2]]
    total = 0.0
    pair_rows: List[dict] = []
    run_details: List[dict] = []
    total_characteristic_points = 0
    total_segments = 0
    for run_id, frame_indices in enumerate(
            _continuous_valid_runs(projection, time_s, maximum_step_s), 1):
        run_points = projection[frame_indices]
        characteristic_local = extract_mdl_characteristic_indices(run_points, mdl_advantage)
        characteristic_frames = frame_indices[characteristic_local]
        characteristic_points = projection[characteristic_frames]
        vectors = np.diff(characteristic_points, axis=0)
        lengths = np.linalg.norm(vectors, axis=1)
        nonzero = lengths > 1e-9
        vectors = vectors[nonzero]
        lengths = lengths[nonzero]
        segment_frame_pairs = np.column_stack(
            (characteristic_frames[:-1], characteristic_frames[1:]))[nonzero]
        run_complexity = 0.0
        for pair_index in range(max(0, len(vectors) - 1)):
            first_length = float(lengths[pair_index])
            second_length = float(lengths[pair_index + 1])
            cosine = float(np.clip(
                np.dot(vectors[pair_index], vectors[pair_index + 1])
                / (first_length * second_length), -1.0, 1.0))
            angle_difference_rad = math.acos(cosine)
            length_ratio = max(first_length, second_length) / min(
                first_length, second_length)
            pair_complexity = angle_difference_rad * length_ratio
            run_complexity += pair_complexity
            pair_rows.append({
                "run_id": run_id,
                "pair_index": pair_index + 1,
                "first_start_frame": int(segment_frame_pairs[pair_index, 0]),
                "shared_turn_frame": int(segment_frame_pairs[pair_index, 1]),
                "second_end_frame": int(segment_frame_pairs[pair_index + 1, 1]),
                "angle_difference_rad": angle_difference_rad,
                "length_ratio": length_ratio,
                "pair_complexity": pair_complexity,
            })
        total += run_complexity
        total_characteristic_points += int(len(characteristic_frames))
        total_segments += int(len(vectors))
        run_details.append({
            "run_id": run_id,
            "start_frame": int(frame_indices[0]),
            "end_frame": int(frame_indices[-1]),
            "input_point_count": int(len(frame_indices)),
            "characteristic_frames": [int(value) for value in characteristic_frames],
            "segment_count": int(len(vectors)),
            "complexity": run_complexity,
        })
    return {
        "value": total,
        "formula": "sum(acos(cosine_between_adjacent_vectors) * max_length/min_length)",
        "aggregation": "single_selected_body_trajectory",
        "projection_plane": "sensor_x_z",
        "mdl_advantage": mdl_advantage,
        "valid_run_count": len(run_details),
        "characteristic_point_count": total_characteristic_points,
        "segment_count": total_segments,
        "runs": run_details,
        "pairs": pair_rows,
    }


def average_knn_distance(points: np.ndarray, k: int) -> float:
    """Mean distance from every pose sample to its k nearest pose samples."""
    points = np.asarray(points, dtype=float)
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 2:
        return 0.0
    effective_k = min(max(1, int(k)), len(points) - 1)
    distances = cKDTree(points).query(points, k=effective_k + 1)[0][:, 1:]
    return float(np.mean(distances))


def _linear_detrend(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    if len(values) < 2:
        return values - np.mean(values, axis=0, keepdims=True)
    sample_index = np.arange(len(values), dtype=float)
    design = np.column_stack((sample_index, np.ones(len(values))))
    coefficients = np.linalg.lstsq(design, values, rcond=None)[0]
    return values - design @ coefficients


def spectral_entropy_01(values: np.ndarray) -> float:
    """Normalized spectral entropy of a multiaxis trajectory."""
    values = np.asarray(values, dtype=float)
    if len(values) < 8:
        return 0.0
    detrended = _linear_detrend(values)
    power = np.sum(np.abs(np.fft.rfft(detrended, axis=0)) ** 2, axis=1)
    if len(power):
        power[0] = 0.0
    total_power = float(np.sum(power))
    if total_power <= 1e-12:
        return 0.0
    probability = power[power > 0.0] / total_power
    if len(probability) <= 1:
        return 0.0
    entropy = -float(np.sum(probability * np.log(probability))) / math.log(len(probability))
    return float(np.clip(entropy, 0.0, 1.0))


def maximum_periodic_autocorrelation(values: np.ndarray, fps: float,
                                     minimum_period_s: float,
                                     maximum_period_s: float) -> float:
    """Maximum normalized trajectory autocorrelation over candidate periods."""
    values = np.asarray(values, dtype=float)
    if len(values) < 4:
        return 0.0
    detrended = _linear_detrend(values)
    minimum_lag = max(1, int(round(minimum_period_s * fps)))
    maximum_lag = min(int(round(maximum_period_s * fps)), len(values) // 2)
    if maximum_lag < minimum_lag:
        return 0.0
    correlations = []
    for lag in range(minimum_lag, maximum_lag + 1):
        first = detrended[:-lag]
        second = detrended[lag:]
        denominator = math.sqrt(float(np.sum(first * first) * np.sum(second * second)))
        if denominator > 1e-12:
            correlations.append(float(np.sum(first * second)) / denominator)
    return float(np.clip(max(correlations, default=0.0), 0.0, 1.0))


def joint_nonperiodicity(points: np.ndarray, time_s: np.ndarray, fps: float,
                         maximum_step_s: float, minimum_period_s: float,
                         maximum_period_s: float) -> Tuple[float, float, float]:
    weighted_entropy = 0.0
    weighted_autocorrelation = 0.0
    sample_count = 0
    for frame_indices in _continuous_valid_runs(points, time_s, maximum_step_s):
        values = points[frame_indices]
        if len(values) < max(8, int(round(minimum_period_s * fps)) + 2):
            continue
        weight = len(values)
        weighted_entropy += spectral_entropy_01(values) * weight
        weighted_autocorrelation += maximum_periodic_autocorrelation(
            values, fps, minimum_period_s, maximum_period_s) * weight
        sample_count += weight
    if not sample_count:
        return 0.0, 0.0, 0.0
    entropy = weighted_entropy / sample_count
    autocorrelation = weighted_autocorrelation / sample_count
    nonperiodicity = 0.6 * entropy + 0.4 * (1.0 - autocorrelation)
    return float(np.clip(nonperiodicity, 0.0, 1.0)), entropy, autocorrelation


def acceleration_event_count(points: np.ndarray, time_s: np.ndarray,
                             maximum_step_s: float) -> Tuple[int, Optional[float]]:
    """Count contiguous acceleration bursts above median + 3*MAD."""
    acceleration_runs: List[np.ndarray] = []
    for frame_indices in _continuous_valid_runs(points, time_s, maximum_step_s):
        if len(frame_indices) < 4:
            continue
        run_points = points[frame_indices]
        run_time = time_s[frame_indices]
        dt = np.diff(run_time)
        velocity = np.diff(run_points, axis=0) / dt[:, None]
        velocity_dt = (dt[:-1] + dt[1:]) / 2.0
        acceleration = np.linalg.norm(np.diff(velocity, axis=0) / velocity_dt[:, None], axis=1)
        acceleration_runs.append(acceleration)
    if not acceleration_runs:
        return 0, None
    all_acceleration = np.concatenate(acceleration_runs)
    median = float(np.median(all_acceleration))
    mad = float(np.median(np.abs(all_acceleration - median)))
    threshold = median + 3.0 * mad
    events = 0
    for acceleration in acceleration_runs:
        above = acceleration > threshold
        events += sum(1 for _ in _contiguous_runs(above))
    return int(events), threshold


def estimate_leg_length_mm(positions: np.ndarray) -> Optional[float]:
    estimates = []
    for hip, knee, ankle in ((HIP_LEFT, KNEE_LEFT, ANKLE_LEFT),
                             (HIP_RIGHT, KNEE_RIGHT, ANKLE_RIGHT)):
        thigh = np.linalg.norm(positions[:, hip] - positions[:, knee], axis=1)
        shank = np.linalg.norm(positions[:, knee] - positions[:, ankle], axis=1)
        length = thigh + shank
        estimates.extend(length[np.isfinite(length) & (length > 1.0)])
    if not estimates:
        return None
    return float(np.median(estimates))


def calculate_lower_limb_richness(
        body_positions: np.ndarray, time_s: np.ndarray, fps: float,
        maximum_step_s: float, knn_k: int, coverage_reference: float,
        j_reference: float, minimum_period_s: float,
        maximum_period_s: float) -> Dict[str, object]:
    """Calculate C/N/J richness independently for six lower-limb joints."""
    leg_length_mm = estimate_leg_length_mm(body_positions)
    if leg_length_mm is None or leg_length_mm <= 1e-9:
        return {
            "value": None, "leg_length_mm": None, "joint_count": 0,
            "mean_coverage": None, "mean_nonperiodicity": None,
            "mean_abruptness": None, "joints": [],
        }
    joints = []
    for joint_id in LOWER_JOINTS:
        points = body_positions[:, joint_id]
        valid_points = points[np.all(np.isfinite(points), axis=1)]
        coverage_raw = average_knn_distance(valid_points / leg_length_mm, knn_k)
        coverage = coverage_raw / (coverage_raw + coverage_reference)
        nonperiodicity, entropy, autocorrelation = joint_nonperiodicity(
            points, time_s, fps, maximum_step_s, minimum_period_s, maximum_period_s)
        event_count, acceleration_threshold = acceleration_event_count(
            points, time_s, maximum_step_s)
        abruptness = event_count / (event_count + j_reference)
        richness = 100.0 * (0.35 * coverage + 0.35 * nonperiodicity + 0.30 * abruptness)
        joints.append({
            "joint_id": joint_id,
            "joint_name": JOINT_NAMES[joint_id],
            "valid_sample_count": int(len(valid_points)),
            "coverage_knn_mean_leg_lengths": coverage_raw,
            "coverage": float(np.clip(coverage, 0.0, 1.0)),
            "spectral_entropy": entropy,
            "maximum_periodic_autocorrelation": autocorrelation,
            "nonperiodicity": nonperiodicity,
            "acceleration_threshold_mm_s2": acceleration_threshold,
            "acceleration_event_count": event_count,
            "abruptness_normalized": float(np.clip(abruptness, 0.0, 1.0)),
            "richness": richness,
        })
    return {
        "value": float(np.mean([joint["richness"] for joint in joints])),
        "leg_length_mm": leg_length_mm,
        "joint_count": len(joints),
        "mean_coverage": float(np.mean([joint["coverage"] for joint in joints])),
        "mean_nonperiodicity": float(np.mean([joint["nonperiodicity"] for joint in joints])),
        "mean_abruptness": float(np.mean([joint["abruptness_normalized"] for joint in joints])),
        "joints": joints,
    }


def center_speed_and_windows(pelvis: np.ndarray, time_s: np.ndarray,
                             window_s: float, maximum_step_s: float) -> Tuple[np.ndarray, List[dict]]:
    speed = np.full(len(time_s), np.nan)
    dt = np.diff(time_s)
    delta = pelvis[1:] - pelvis[:-1]
    valid = np.all(np.isfinite(delta), axis=1) & (dt > 0) & (dt <= maximum_step_s)
    speed[np.flatnonzero(valid) + 1] = np.linalg.norm(delta[valid], axis=1) / dt[valid]
    windows: List[dict] = []
    start = 0.0
    end_time = float(time_s[-1])
    while start <= end_time:
        end = start + window_s
        values = speed[(time_s >= start) & (time_s < end) & np.isfinite(speed)]
        mean = float(np.mean(values)) if len(values) else float("nan")
        standard_deviation = float(np.std(values, ddof=1)) if len(values) > 1 else float("nan")
        cv = standard_deviation / mean * 100.0 if mean > 1e-12 and math.isfinite(standard_deviation) else float("nan")
        windows.append({
            "window_start_s": start,
            "window_end_s": min(end, end_time),
            "sample_count": int(len(values)),
            "mean_speed_mm_s": mean,
            "speed_sd_mm_s": standard_deviation,
            "speed_cv_percent": cv,
        })
        start = end
    return speed, windows


def total_turning_degrees(positions: np.ndarray, time_s: np.ndarray,
                          maximum_step_s: float) -> Tuple[float, np.ndarray]:
    shoulder_line = positions[:, SHOULDER_RIGHT] - positions[:, SHOULDER_LEFT]
    vertical = np.asarray([0.0, 1.0, 0.0])
    forward = np.cross(np.broadcast_to(vertical, shoulder_line.shape), shoulder_line)
    norm_xz = np.linalg.norm(forward[:, [0, 2]], axis=1)
    angle = np.full(len(positions), np.nan)
    valid = np.all(np.isfinite(forward), axis=1) & (norm_xz > 1e-6)
    angle[valid] = np.arctan2(forward[valid, 0], forward[valid, 2])
    total = 0.0
    for start, end in _contiguous_runs(np.isfinite(angle)):
        segment = np.unwrap(angle[start:end])
        if len(segment) < 2:
            continue
        step_valid = np.diff(time_s[start:end]) <= maximum_step_s
        total += float(np.sum(np.abs(np.diff(segment)[step_valid])))
    return math.degrees(total), np.degrees(angle)


def voxel_downsample(points: np.ndarray, voxel_mm: float, maximum_points: int) -> np.ndarray:
    points = points[np.all(np.isfinite(points), axis=1)]
    if not len(points):
        return points
    keys = np.floor(points / voxel_mm).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    counts = np.bincount(inverse)
    reduced = np.column_stack([
        np.bincount(inverse, weights=points[:, axis]) / counts for axis in range(3)
    ])
    if len(reduced) > maximum_points:
        generator = np.random.default_rng(20260820)
        reduced = reduced[generator.choice(len(reduced), maximum_points, replace=False)]
    return reduced


def sample_bone_segments(positions: np.ndarray, spacing_mm: float) -> np.ndarray:
    """Add evenly spaced points along every valid parent-child bone segment."""
    if spacing_mm <= 0:
        raise ValueError("Bone sample spacing must be positive")
    original = positions.reshape(-1, 3)
    point_groups = [original[np.all(np.isfinite(original), axis=1)]]
    for frame in positions:
        for child, parent in enumerate(PARENT_JOINT_IDS):
            if parent < 0:
                continue
            start = frame[parent]
            end = frame[child]
            if not (np.all(np.isfinite(start)) and np.all(np.isfinite(end))):
                continue
            length = float(np.linalg.norm(end - start))
            intervals = max(1, int(math.ceil(length / spacing_mm)))
            if intervals <= 1:
                continue
            fractions = np.arange(1, intervals, dtype=float)[:, None] / intervals
            point_groups.append(start + fractions * (end - start))
    return np.concatenate(point_groups, axis=0)


def _alpha_tetrahedra(points: np.ndarray) -> List[Tuple[np.ndarray, float, float]]:
    tetrahedralization = Delaunay(points, qhull_options="QJ")
    records: List[Tuple[np.ndarray, float, float]] = []
    for simplex in tetrahedralization.simplices:
        tetra = points[simplex]
        matrix = 2.0 * (tetra[1:] - tetra[0])
        rhs = np.sum(tetra[1:] * tetra[1:], axis=1) - np.sum(tetra[0] * tetra[0])
        try:
            center = np.linalg.solve(matrix, rhs)
        except np.linalg.LinAlgError:
            continue
        radius = float(np.linalg.norm(center - tetra[0]))
        tetra_volume = abs(float(np.linalg.det(tetra[1:] - tetra[0]))) / 6.0
        if math.isfinite(radius) and tetra_volume >= 1e-6:
            records.append((simplex, radius, tetra_volume))
    return records


def _alpha_shape_from_tetrahedra(points: np.ndarray,
                                  records: Sequence[Tuple[np.ndarray, float, float]],
                                  alpha_radius_mm: float) -> Dict[str, object]:
    boundary_counts: Dict[Tuple[int, int, int], int] = {}
    volume = 0.0
    kept = 0
    for simplex, radius, tetra_volume in records:
        if radius > alpha_radius_mm:
            continue
        volume += tetra_volume
        kept += 1
        a, b, c, d = (int(value) for value in simplex)
        for face in ((a, b, c), (a, b, d), (a, c, d), (b, c, d)):
            key = tuple(sorted(face))
            boundary_counts[key] = boundary_counts.get(key, 0) + 1
    faces = np.asarray([face for face, count in boundary_counts.items() if count == 1], dtype=np.int32)
    if kept == 0 or len(faces) == 0:
        raise ValueError("Alpha Shape is empty; increase --alpha-radius-mm")
    return {
        "points": points,
        "faces": faces,
        "volume_mm3": volume,
        "alpha_radius_mm": float(alpha_radius_mm),
        "kept_tetrahedra": kept,
    }


def alpha_shapes_3d(points: np.ndarray, alpha_radii_mm: Sequence[float]) -> List[Dict[str, object]]:
    if len(points) < 5:
        raise ValueError("Alpha Shape requires at least five spatial points")
    records = _alpha_tetrahedra(points)
    return [_alpha_shape_from_tetrahedra(points, records, radius) for radius in alpha_radii_mm]


def alpha_shape_3d(points: np.ndarray, alpha_radius_mm: Optional[float]) -> Dict[str, object]:
    if len(points) < 5:
        raise ValueError("Alpha Shape requires at least five spatial points")
    if alpha_radius_mm is None:
        nearest = cKDTree(points).query(points, k=2)[0][:, 1]
        alpha_radius_mm = float(np.clip(np.median(nearest) * 4.0, 60.0, 250.0))
    return alpha_shapes_3d(points, [alpha_radius_mm])[0]


def _equal_3d_axes(axis: plt.Axes, points: np.ndarray) -> None:
    finite = points[np.all(np.isfinite(points), axis=1)]
    if not len(finite):
        return
    minimum, maximum = finite.min(axis=0), finite.max(axis=0)
    center = (minimum + maximum) / 2.0
    radius = max(float(np.max(maximum - minimum)) / 2.0, 1.0)
    axis.set_xlim(center[0] - radius, center[0] + radius)
    axis.set_ylim(center[1] - radius, center[1] + radius)
    axis.set_zlim(center[2] - radius, center[2] + radius)
    axis.set_box_aspect((1, 1, 1))


def x_up_plot_coordinates(points: np.ndarray) -> np.ndarray:
    """Map [X, Y, Z] data so original X is the vertical Matplotlib axis."""
    return np.asarray(points)[..., [1, 2, 0]]


def sensor_y_down_plot_coordinates(points: np.ndarray) -> np.ndarray:
    """Map sensor [X, Y, Z] to plot axes [horizontal X, depth Z, vertical Y]."""
    return np.asarray(points)[..., [0, 2, 1]]


def x_up_skeleton_segments(points: np.ndarray,
                           skeleton_joint_ids: Sequence[int]) -> np.ndarray:
    """Build all valid per-frame parent-child segments for an X-up plot."""
    included = set(skeleton_joint_ids)
    segments = []
    for frame in points:
        for child in skeleton_joint_ids:
            parent = PARENT_JOINT_IDS[child]
            if parent not in included:
                continue
            endpoints = frame[[parent, child]]
            if np.all(np.isfinite(endpoints)):
                segments.append(x_up_plot_coordinates(endpoints))
    return np.asarray(segments, dtype=float).reshape(-1, 2, 3)


def plot_trajectories(points: np.ndarray, joint_ids: Sequence[int], title: str,
                      output_path: Path,
                      skeleton_joint_ids: Optional[Sequence[int]] = None) -> None:
    figure = plt.figure(figsize=(10, 8), constrained_layout=True)
    axis = figure.add_subplot(111, projection="3d")
    collected = []
    for joint_id in joint_ids:
        trajectory = x_up_plot_coordinates(points[:, joint_id])
        axis.plot(trajectory[:, 0], trajectory[:, 1], trajectory[:, 2],
                  linewidth=1.2, label=JOINT_NAMES[joint_id])
        collected.append(trajectory)
    if skeleton_joint_ids:
        segments = x_up_skeleton_segments(points, skeleton_joint_ids)
        if len(segments):
            skeleton_lines = Line3DCollection(
                segments, colors=[(0.08, 0.10, 0.14, 0.055)], linewidths=0.35)
            axis.add_collection3d(skeleton_lines)
        skeleton_points = x_up_plot_coordinates(points[:, skeleton_joint_ids].reshape(-1, 3))
        collected.append(skeleton_points)
    all_points = np.concatenate(collected, axis=0)
    _equal_3d_axes(axis, all_points)
    axis.set(title=f"{title} (X-up)", xlabel="Body Y (mm)", ylabel="Body Z (mm)",
             zlabel="Body X / Up (mm)")
    axis.legend(fontsize=8, ncol=2, loc="upper left")
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def plot_center_trajectory(pelvis: np.ndarray, output_path: Path) -> None:
    figure = plt.figure(figsize=(9, 8), constrained_layout=True)
    axis = figure.add_subplot(111, projection="3d")
    display_points = sensor_y_down_plot_coordinates(pelvis)
    axis.plot(display_points[:, 0], display_points[:, 1], display_points[:, 2],
              color="#d62728", linewidth=1.5)
    _equal_3d_axes(axis, display_points)
    axis.invert_zaxis()
    axis.set(title="Pelvis / center trajectory in sensor coordinates (Y-down)",
             xlabel="Sensor X / Right (mm)", ylabel="Sensor Z / Forward (mm)",
             zlabel="Sensor Y / Down (mm)")
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def plot_trajectory_complexity(pelvis: np.ndarray, complexity: Dict[str, object],
                               output_path: Path) -> None:
    projection = np.asarray(pelvis)[:, [0, 2]]
    figure, axis = plt.subplots(figsize=(8, 7), constrained_layout=True)
    axis.plot(projection[:, 0], projection[:, 1], color="#9aa4b2", linewidth=0.8,
              alpha=0.55, label="Filtered pelvis trajectory")
    for run_index, run in enumerate(complexity["runs"]):
        frames = np.asarray(run["characteristic_frames"], dtype=int)
        points = projection[frames]
        axis.plot(points[:, 0], points[:, 1], color="#d62728", linewidth=1.8,
                  marker="o", markersize=3.5,
                  label="MDL characteristic polyline" if run_index == 0 else None)
    axis.set(title=f"Pelvis trajectory complexity = {complexity['value']:.4f}",
             xlabel="Sensor X / Right (mm)", ylabel="Sensor Z / Forward (mm)")
    axis.set_aspect("equal", adjustable="datalim")
    axis.grid(alpha=0.25)
    axis.legend()
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def plot_speed(time_s: np.ndarray, speed: np.ndarray, windows: Sequence[dict], output_path: Path) -> None:
    figure, axis = plt.subplots(figsize=(11, 5), constrained_layout=True)
    axis.plot(time_s, speed, color="#1f77b4", linewidth=1.0, alpha=0.75, label="Instantaneous speed")
    for window in windows:
        mean = window["mean_speed_mm_s"]
        if math.isfinite(mean):
            axis.hlines(mean, window["window_start_s"], window["window_end_s"],
                        color="#d62728", linewidth=2.0)
    axis.set(title="Pelvis speed and 5-second window means", xlabel="Time (s)", ylabel="Speed (mm/s)")
    axis.grid(alpha=0.25)
    axis.legend()
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def plot_alpha_shape(shape: Dict[str, object], output_path: Path,
                     sensor_y_down: bool = True) -> None:
    points = np.asarray(shape["points"])
    display_points = sensor_y_down_plot_coordinates(points) if sensor_y_down else points
    faces = np.asarray(shape["faces"])
    if len(faces) > 20_000:
        faces = faces[np.linspace(0, len(faces) - 1, 20_000, dtype=int)]
    figure = plt.figure(figsize=(10, 8), constrained_layout=True)
    axis = figure.add_subplot(111, projection="3d")
    mesh = Poly3DCollection(display_points[faces], alpha=0.32, facecolor="#4c78a8",
                            edgecolor="#1f3552", linewidth=0.08)
    axis.add_collection3d(mesh)
    _equal_3d_axes(axis, display_points)
    if sensor_y_down:
        axis.invert_zaxis()
        axis.set(title=f"3D Alpha Shape in sensor coordinates, Y-down ({shape['volume_mm3'] / 1e9:.4f} m³)",
                 xlabel="Sensor X / Right (mm)", ylabel="Sensor Z / Forward (mm)",
                 zlabel="Sensor Y / Down (mm)")
    else:
        axis.set(title=f"3D Alpha Shape swept volume ({shape['volume_mm3'] / 1e9:.4f} m³)",
                 xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def _json_number(value: float) -> Optional[float]:
    return float(value) if math.isfinite(float(value)) else None


def write_metrics(output_directory: Path, metrics: Sequence[dict], details: dict,
                  windows: Sequence[dict]) -> None:
    with (output_directory / "metrics.csv").open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=["metric", "value", "unit", "description"])
        writer.writeheader()
        writer.writerows(metrics)
    with (output_directory / "window_velocity.csv").open("w", encoding="utf-8-sig", newline="") as handle:
        fieldnames = ["window_start_s", "window_end_s", "sample_count",
                      "mean_speed_mm_s", "speed_sd_mm_s", "speed_cv_percent"]
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for window in windows:
            writer.writerow({key: (_json_number(value) if isinstance(value, float) else value)
                             for key, value in window.items()})
    with (output_directory / "metrics.json").open("w", encoding="utf-8") as handle:
        json.dump(details, handle, ensure_ascii=False, indent=2, allow_nan=False)


def analyze(args: argparse.Namespace) -> Dict[str, object]:
    data = load_recording(args.input, args.body_id, args.analysis_duration_s)
    time_s = data["time_s"]
    positions = preprocess_positions(
        data["positions"], data["confidence"], args.fps, args.min_confidence,
        args.cutoff_hz, args.filter_order, args.max_interpolation_gap_s, args.outlier_sigma)
    orientations = preprocess_quaternions(
        data["orientations"], data["confidence"], args.fps, args.min_confidence,
        args.cutoff_hz, args.filter_order, args.max_interpolation_gap_s)
    body_positions, orientation_fallback_frames = pelvis_centered_coordinates(
        positions, orientations[:, PELVIS], rotate_axes=not args.translation_only_body_frame)
    pelvis = positions[:, PELVIS]
    analyzed_frames = int(np.sum(np.all(np.isfinite(pelvis), axis=1)))
    maximum_step_s = max(args.max_interpolation_gap_s + 1.0 / args.fps, 1.5 / args.fps)

    upper_distance = summed_path_length(
        body_positions[:, UPPER_JOINTS], time_s, maximum_step_s)
    lower_distance = summed_path_length(
        body_positions[:, LOWER_JOINTS], time_s, maximum_step_s)
    center_distance = summed_path_length(pelvis, time_s, maximum_step_s)
    trajectory_complexity = calculate_trajectory_complexity(
        pelvis, time_s, maximum_step_s, args.trajectory_mdl_advantage)
    lower_limb_richness = calculate_lower_limb_richness(
        body_positions, time_s, args.fps, maximum_step_s,
        args.richness_knn_k, args.richness_c_reference,
        args.richness_j_reference, args.richness_min_period_s,
        args.richness_max_period_s)
    speed, windows = center_speed_and_windows(pelvis, time_s, args.window_s, maximum_step_s)
    valid_cv = [window["speed_cv_percent"] for window in windows if math.isfinite(window["speed_cv_percent"])]
    mean_window_cv = float(np.mean(valid_cv)) if valid_cv else float("nan")
    turning_degrees, turning_angle = total_turning_degrees(positions, time_s, maximum_step_s)

    volume_positions = positions if args.volume_frame == "world" else body_positions
    sampled_volume_points = sample_bone_segments(volume_positions, args.bone_sample_spacing_mm)
    volume_points = voxel_downsample(sampled_volume_points, args.voxel_mm, args.max_alpha_points)
    shape = alpha_shape_3d(volume_points, args.alpha_radius_mm)

    args.output.mkdir(parents=True, exist_ok=True)
    plot_trajectories(body_positions, UPPER_JOINTS, "Upper-limb trajectories in pelvis coordinates",
                      args.output / "upper_limb_trajectories.png", UPPER_SKELETON_JOINTS)
    plot_trajectories(body_positions, LOWER_JOINTS, "Lower-limb trajectories in pelvis coordinates",
                      args.output / "lower_limb_trajectories.png", LOWER_SKELETON_JOINTS)
    plot_center_trajectory(pelvis, args.output / "center_trajectory.png")
    plot_trajectory_complexity(
        pelvis, trajectory_complexity, args.output / "trajectory_complexity.png")
    plot_speed(time_s, speed, windows, args.output / "center_speed.png")
    plot_alpha_shape(shape, args.output / "swept_volume_alpha_shape.png",
                     sensor_y_down=args.volume_frame == "world")

    metrics = [
        {"metric": "upper_limb_motion_distance", "value": upper_distance, "unit": "mm",
         "description": "CSV实际录制时段内上肢主要节点累计移动距离"},
        {"metric": "lower_limb_motion_distance", "value": lower_distance, "unit": "mm",
         "description": "CSV实际录制时段内下肢主要节点累计移动距离"},
        {"metric": "lower_limb_movement_richness", "value": lower_limb_richness["value"],
         "unit": "score_0_100",
         "description": "双侧踝膝髋六关节姿态覆盖度、非周期性和突变程度综合分的平均值"},
        {"metric": "center_trajectory_length", "value": center_distance, "unit": "mm",
         "description": "CSV实际录制时段内0号关节点深度相机坐标累计轨迹长度"},
        {"metric": "trajectory_complexity", "value": trajectory_complexity["value"],
         "unit": "score",
         "description": "0号关节点X-Z投影经MDL分段后，相邻向量夹角(弧度)与长度比乘积之和"},
        {"metric": "center_speed_cv_mean", "value": mean_window_cv, "unit": "%",
         "description": "各5秒窗口速率CV的算术平均"},
        {"metric": "swept_volume", "value": float(shape["volume_mm3"]) / 1e9, "unit": "m^3",
         "description": ("全部关节点在深度相机坐标中的三维Alpha Shape体积"
                         if args.volume_frame == "world" else
                         "全部关节点在PELVIS坐标中的三维Alpha Shape体积")},
        {"metric": "total_turning", "value": turning_degrees, "unit": "degree",
         "description": "肩线水平前向向量相对传感器Z轴的累计绝对旋转角"},
    ]
    for metric in metrics:
        if metric["value"] is not None:
            metric["value"] = _json_number(float(metric["value"]))

    details = {
        "input_file": str(args.input.resolve()),
        "body_selection_mode": data["selection_mode"],
        "selected_body_id": (int(data["requested_body_id"])
                             if data["requested_body_id"] is not None else None),
        "primary_source_body_id": int(data["body_id"]),
        "source_body_ids": [int(value) for value in data["source_body_ids"]],
        "selected_body_frame_counts": {
            str(identifier): int(count)
            for identifier, count in data["selected_body_counts"].items()
        },
        "body_id_switch_count": len(data["body_id_switches"]),
        "body_id_switches": data["body_id_switches"],
        "multi_body_frame_count": int(data["multi_body_frame_count"]),
        "available_body_ids": [int(value) for value in data["available_body_ids"]],
        "all_file_body_ids": [int(value) for value in data["all_file_body_ids"]],
        "total_csv_frames": int(data["original_frame_count"]),
        "analysis_window_frames": int(data["analysis_frame_count"]),
        "analyzed_frames": analyzed_frames,
        "recording_duration_s": float(data["original_recording_duration_s"]),
        "analysis_window_duration_s": float(data["analysis_window_duration_s"]),
        "analysis_window_start_offset_s": float(data["analysis_window_start_offset_s"]),
        "duration_trimmed": bool(data["duration_trimmed"]),
        "parameters": {
            "fps": args.fps,
            "analysis_duration_limit_s": args.analysis_duration_s,
            "minimum_confidence": args.min_confidence,
            "butterworth_cutoff_hz": args.cutoff_hz,
            "butterworth_order": args.filter_order,
            "maximum_interpolation_gap_s": args.max_interpolation_gap_s,
            "outlier_sigma": args.outlier_sigma,
            "window_s": args.window_s,
            "trajectory_mdl_advantage": args.trajectory_mdl_advantage,
            "richness_knn_k": args.richness_knn_k,
            "richness_c_reference_leg_lengths": args.richness_c_reference,
            "richness_j_reference_events": args.richness_j_reference,
            "richness_minimum_period_s": args.richness_min_period_s,
            "richness_maximum_period_s": args.richness_max_period_s,
            "body_frame": "translation_only" if args.translation_only_body_frame else "pelvis_position_and_orientation",
            "body_frame_orientation_fallback_frames": orientation_fallback_frames,
            "volume_frame": args.volume_frame,
            "bone_sample_spacing_mm": args.bone_sample_spacing_mm,
            "points_before_voxel_downsample": int(len(sampled_volume_points)),
            "voxel_mm": args.voxel_mm,
            "alpha_radius_mm": float(shape["alpha_radius_mm"]),
            "alpha_input_points": int(len(volume_points)),
            "alpha_kept_tetrahedra": int(shape["kept_tetrahedra"]),
        },
        "observed_path_lengths_mm": {
            "upper_limb_joint_sum": upper_distance,
            "lower_limb_joint_sum": lower_distance,
            "center": center_distance,
        },
        "metrics": {metric["metric"]: {"value": metric["value"], "unit": metric["unit"]}
                    for metric in metrics},
        "window_velocity": [
            {key: (_json_number(value) if isinstance(value, float) else value)
             for key, value in window.items()} for window in windows
        ],
        "trajectory_complexity": trajectory_complexity,
        "lower_limb_movement_richness": lower_limb_richness,
    }
    write_metrics(args.output, metrics, details, windows)
    with (args.output / "trajectory_complexity.csv").open(
            "w", encoding="utf-8-sig", newline="") as handle:
        fieldnames = ["run_id", "pair_index", "first_start_frame", "shared_turn_frame",
                      "second_end_frame", "angle_difference_rad", "length_ratio",
                      "pair_complexity"]
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(trajectory_complexity["pairs"])
    with (args.output / "lower_limb_richness.csv").open(
            "w", encoding="utf-8-sig", newline="") as handle:
        fieldnames = [
            "joint_id", "joint_name", "valid_sample_count",
            "coverage_knn_mean_leg_lengths", "coverage", "spectral_entropy",
            "maximum_periodic_autocorrelation", "nonperiodicity",
            "acceleration_threshold_mm_s2", "acceleration_event_count",
            "abruptness_normalized", "richness",
        ]
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(lower_limb_richness["joints"])
    with (args.output / "turning_angle.csv").open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time_s", "forward_angle_deg"])
        for timestamp, angle in zip(time_s, turning_angle):
            writer.writerow([timestamp, _json_number(float(angle))])
    return details


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Analyze Femto Bolt skeleton recording CSV")
    parser.add_argument("input", type=Path, help="Recorder CSV path")
    parser.add_argument("--output", type=Path, default=Path("output"), help="Output directory")
    parser.add_argument(
        "--body-id", type=int, default=None,
        help="Analyze one fixed SDK Body ID; default stitches all IDs as one person")
    parser.add_argument(
        "--analysis-duration-s", type=float, default=180.0,
        help="Analyze only this many seconds from the end of longer recordings")
    parser.add_argument("--fps", type=float, default=15.0, help="Normalization/filter sample rate")
    parser.add_argument("--min-confidence", type=int, choices=range(4), default=2,
                        help="Minimum SDK joint confidence (default MEDIUM=2)")
    parser.add_argument("--cutoff-hz", type=float, default=3.0, help="Butterworth low-pass cutoff")
    parser.add_argument("--filter-order", type=int, default=4, help="Butterworth filter order")
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.20,
                        help="Only interpolate missing runs up to this duration")
    parser.add_argument("--outlier-sigma", type=float, default=6.0, help="Robust position outlier threshold")
    parser.add_argument("--window-s", type=float, default=5.0, help="Speed variability window")
    parser.add_argument("--trajectory-mdl-advantage", type=float, default=0.0,
                        help="Extra MDL evidence required before adding a characteristic point")
    parser.add_argument("--richness-knn-k", type=int, default=5,
                        help="Nearest neighbours used for lower-limb pose coverage")
    parser.add_argument("--richness-c-reference", type=float, default=0.05,
                        help="Coverage saturation reference in leg-length units")
    parser.add_argument("--richness-j-reference", type=float, default=10.0,
                        help="Acceleration-event reference used by J/(J+J_ref)")
    parser.add_argument("--richness-min-period-s", type=float, default=0.5)
    parser.add_argument("--richness-max-period-s", type=float, default=4.0)
    parser.add_argument("--translation-only-body-frame", action="store_true",
                        help="Do not rotate pelvis-centered points by pelvis orientation")
    parser.add_argument("--volume-frame", choices=("world", "body"), default="world")
    parser.add_argument("--bone-sample-spacing-mm", type=float, default=30.0,
                        help="Maximum spacing of points added along bone segments")
    parser.add_argument("--voxel-mm", type=float, default=30.0, help="Alpha Shape voxel size")
    parser.add_argument("--max-alpha-points", type=int, default=120000)
    parser.add_argument("--alpha-radius-mm", type=float, default=100.0,
                        help="Maximum tetrahedron circumsphere radius (default: 100 mm)")
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if (args.fps <= 0 or args.analysis_duration_s <= 0 or args.window_s <= 0
            or args.voxel_mm <= 0 or args.max_alpha_points < 5
            or args.bone_sample_spacing_mm <= 0 or args.trajectory_mdl_advantage < 0
            or args.richness_knn_k < 1 or args.richness_c_reference <= 0
            or args.richness_j_reference <= 0 or args.richness_min_period_s <= 0
            or args.richness_max_period_s <= args.richness_min_period_s):
        parser.error("fps, analysis-duration-s, window-s, voxel-mm, and bone-sample-spacing-mm "
                     "must be positive; max-alpha-points must be at least 5; "
                     "richness parameters must be valid; trajectory-mdl-advantage must be non-negative")
    try:
        details = analyze(args)
    except Exception as error:
        parser.exit(1, f"Analysis failed: {error}\n")
    print(json.dumps(details["metrics"], ensure_ascii=False, indent=2))
    print(f"Outputs written to: {args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
