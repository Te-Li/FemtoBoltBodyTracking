import csv
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from motion_analysis import (
    PELVIS, SHOULDER_LEFT, SHOULDER_RIGHT, alpha_shape_3d,
    build_parser, butterworth_filter, center_speed_and_windows,
    acceleration_event_count, average_knn_distance,
    calculate_lower_limb_richness, calculate_trajectory_complexity,
    extract_mdl_characteristic_indices, joint_nonperiodicity,
    load_recording,
    pelvis_centered_coordinates,
    sample_bone_segments, sensor_y_down_plot_coordinates, total_turning_degrees,
    summed_path_length, x_up_plot_coordinates, x_up_skeleton_segments,
)


def _test_body(body_id, pelvis_x, confidence):
    joints = []
    for joint_id in range(32):
        joints.append({
            "id": joint_id,
            "x_mm": pelvis_x + joint_id,
            "y_mm": 0.0,
            "z_mm": 1000.0,
            "confidence": confidence,
            "orientation_w": 1.0,
            "orientation_x": 0.0,
            "orientation_y": 0.0,
            "orientation_z": 0.0,
        })
    return {"id": body_id, "joints": joints}


def _write_test_recording(path, frames, timestamps_us=None):
    if timestamps_us is None:
        timestamps_us = [frame_index * 66667 for frame_index in range(len(frames))]
    with path.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["device_timestamp_us", "unix_timestamp_ms", "bodies_json"])
        for frame_index, (timestamp_us, bodies) in enumerate(zip(timestamps_us, frames)):
            writer.writerow([
                timestamp_us,
                1_700_000_000_000 + frame_index * 67,
                json.dumps(bodies),
            ])


class MotionAnalysisTests(unittest.TestCase):
    def test_default_single_person_mode_stitches_body_ids(self):
        frames = [
            [_test_body(1, 0.0, 3), _test_body(99, 3000.0, 0)],
            [_test_body(7, 20.0, 2), _test_body(99, 3001.0, 3)],
            [],
            [_test_body(7, 40.0, 2)],
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "id_switch.csv"
            _write_test_recording(path, frames)
            result = load_recording(path)
        self.assertEqual(result["selection_mode"], "merged_single_person")
        np.testing.assert_array_equal(result["source_body_ids"], [1, 7])
        np.testing.assert_array_equal(result["selected_body_ids_per_frame"], [1, 7, -1, 7])
        np.testing.assert_allclose(
            result["positions"][:, PELVIS, 0], [0.0, 20.0, np.nan, 40.0], equal_nan=True)
        self.assertEqual(result["multi_body_frame_count"], 2)
        self.assertEqual(result["body_id_switches"], [{
            "frame_index": 1,
            "analysis_frame_index": 1,
            "device_timestamp_us": 66667,
            "from_id": 1,
            "to_id": 7,
        }])

    def test_explicit_body_id_keeps_fixed_id_behavior(self):
        frames = [
            [_test_body(1, 0.0, 3), _test_body(99, 3000.0, 0)],
            [_test_body(7, 20.0, 2), _test_body(99, 3001.0, 3)],
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "fixed_id.csv"
            _write_test_recording(path, frames)
            result = load_recording(path, body_id=99)
        self.assertEqual(result["selection_mode"], "fixed_body_id")
        np.testing.assert_array_equal(result["source_body_ids"], [99])
        np.testing.assert_allclose(result["positions"][:, PELVIS, 0], [3000.0, 3001.0])
        self.assertEqual(result["body_id_switches"], [])

    def test_recording_longer_than_three_minutes_uses_last_three_minutes(self):
        frames = [[_test_body(1, float(index), 3)] for index in range(5)]
        timestamps_us = [0, 60_000_000, 120_000_000, 180_000_000, 240_000_000]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "four_minutes.csv"
            _write_test_recording(path, frames, timestamps_us)
            result = load_recording(path)
        self.assertTrue(result["duration_trimmed"])
        self.assertEqual(result["original_frame_count"], 5)
        self.assertEqual(result["analysis_frame_count"], 4)
        self.assertEqual(result["analysis_start_frame_index"], 1)
        self.assertAlmostEqual(result["original_recording_duration_s"], 240.0)
        self.assertAlmostEqual(result["analysis_window_duration_s"], 180.0)
        self.assertAlmostEqual(result["analysis_window_start_offset_s"], 60.0)
        np.testing.assert_allclose(result["time_s"], [0.0, 60.0, 120.0, 180.0])
        np.testing.assert_allclose(result["positions"][:, PELVIS, 0], [1.0, 2.0, 3.0, 4.0])

    def test_pose_coverage_knn_distance(self):
        repeated = np.zeros((20, 3), dtype=float)
        spread = np.column_stack((np.arange(20, dtype=float), np.zeros((20, 2))))
        self.assertEqual(average_knn_distance(repeated, 5), 0.0)
        self.assertGreater(average_knn_distance(spread, 5), 0.0)

    def test_nonperiodicity_penalizes_strong_periodicity(self):
        fps = 15.0
        time_s = np.arange(300) / fps
        periodic = np.column_stack((np.sin(2 * np.pi * time_s), np.zeros((300, 2))))
        generator = np.random.default_rng(7)
        irregular = generator.normal(size=(300, 3))
        periodic_n, _, periodic_autocorrelation = joint_nonperiodicity(
            periodic, time_s, fps, 0.1, 0.5, 4.0)
        irregular_n, _, _ = joint_nonperiodicity(
            irregular, time_s, fps, 0.1, 0.5, 4.0)
        self.assertGreater(periodic_autocorrelation, 0.8)
        self.assertGreater(irregular_n, periodic_n)

    def test_acceleration_burst_counts_as_one_event(self):
        time_s = np.arange(20, dtype=float) / 10.0
        points = np.column_stack((time_s * 10.0, np.zeros((20, 2))))
        points[10:, 0] += 100.0
        event_count, threshold = acceleration_event_count(points, time_s, 0.2)
        self.assertEqual(event_count, 1)
        self.assertIsNotNone(threshold)

    def test_lower_limb_richness_is_mean_of_six_joints(self):
        fps = 15.0
        time_s = np.arange(180) / fps
        positions = np.zeros((180, 32, 3), dtype=float)
        positions[:, 18] = [-100, 0, 0]
        positions[:, 19] = [-100, 0, 400]
        positions[:, 20] = [-100, 0, 800]
        positions[:, 22] = [100, 0, 0]
        positions[:, 23] = [100, 0, 400]
        positions[:, 24] = [100, 0, 800]
        motion = 50.0 * np.sin(2 * np.pi * time_s)[:, None]
        positions[:, [18, 19, 20, 22, 23, 24], 1] += motion
        result = calculate_lower_limb_richness(
            positions, time_s, fps, 0.1, 5, 0.05, 10.0, 0.5, 4.0)
        self.assertEqual(result["joint_count"], 6)
        self.assertAlmostEqual(
            result["value"], np.mean([joint["richness"] for joint in result["joints"]]))

    def test_mdl_straight_trajectory_has_no_turn_pair(self):
        points = np.column_stack((np.arange(10, dtype=float) * 10.0, np.zeros(10)))
        indices = extract_mdl_characteristic_indices(points)
        np.testing.assert_array_equal(indices, [0, 9])

    def test_mdl_complexity_uses_angle_times_length_ratio(self):
        pelvis = np.zeros((3, 3), dtype=float)
        pelvis[:, [0, 2]] = [[0, 0], [100, 0], [100, 200]]
        result = calculate_trajectory_complexity(
            pelvis, np.asarray([0.0, 1.0, 2.0]), maximum_step_s=1.1)
        self.assertEqual(result["characteristic_point_count"], 3)
        self.assertEqual(result["segment_count"], 2)
        self.assertAlmostEqual(result["pairs"][0]["angle_difference_rad"], np.pi / 2.0)
        self.assertAlmostEqual(result["pairs"][0]["length_ratio"], 2.0)
        self.assertAlmostEqual(result["value"], np.pi)

    def test_trajectory_complexity_does_not_bridge_missing_run(self):
        pelvis = np.full((5, 3), np.nan)
        pelvis[0] = [0, 0, 0]
        pelvis[1] = [100, 0, 0]
        pelvis[3] = [100, 0, 100]
        pelvis[4] = [200, 0, 100]
        result = calculate_trajectory_complexity(
            pelvis, np.arange(5, dtype=float), maximum_step_s=1.1)
        self.assertEqual(result["valid_run_count"], 2)
        self.assertEqual(result["value"], 0.0)

    def test_x_up_plot_axis_mapping(self):
        mapped = x_up_plot_coordinates(np.asarray([[10.0, 20.0, 30.0]]))
        np.testing.assert_allclose(mapped, [[20.0, 30.0, 10.0]])

    def test_skeleton_segments_follow_parent_hierarchy(self):
        positions = np.full((1, 32, 3), np.nan)
        positions[0, PELVIS] = [0.0, 0.0, 0.0]
        positions[0, 18] = [10.0, 20.0, 30.0]
        positions[0, 19] = [40.0, 50.0, 60.0]
        segments = x_up_skeleton_segments(positions, [PELVIS, 18, 19])
        self.assertEqual(segments.shape, (2, 2, 3))
        np.testing.assert_allclose(segments[0], [[0, 0, 0], [20, 30, 10]])
        np.testing.assert_allclose(segments[1], [[20, 30, 10], [50, 60, 40]])

    def test_sensor_y_down_plot_axis_mapping(self):
        mapped = sensor_y_down_plot_coordinates(np.asarray([[10.0, 20.0, 30.0]]))
        np.testing.assert_allclose(mapped, [[10.0, 30.0, 20.0]])

    def test_default_volume_parameters_are_fixed(self):
        args = build_parser().parse_args(["recording.csv"])
        self.assertEqual(args.analysis_duration_s, 180.0)
        self.assertEqual(args.bone_sample_spacing_mm, 30.0)
        self.assertEqual(args.voxel_mm, 30.0)
        self.assertEqual(args.alpha_radius_mm, 100.0)
        self.assertEqual(args.max_alpha_points, 120000)

    def test_pelvis_center_removes_translation(self):
        positions = np.zeros((4, 32, 3), dtype=float)
        positions[:, :, 0] = np.arange(4)[:, None] * 10.0
        positions[:, 1, 1] = 100.0
        orientations = np.zeros((4, 4), dtype=float)
        orientations[:, 0] = 1.0
        centered, fallback = pelvis_centered_coordinates(positions, orientations)
        self.assertEqual(fallback, 0)
        np.testing.assert_allclose(centered[:, PELVIS], 0.0)
        np.testing.assert_allclose(centered[:, 1, 1], 100.0)

    def test_path_length_uses_recorded_duration_without_scaling(self):
        time_s = np.arange(10) / 15.0
        points = np.zeros((10, 1, 3), dtype=float)
        points[:, 0, 0] = np.arange(10) * 10.0
        distance = summed_path_length(points, time_s, 0.2)
        self.assertAlmostEqual(distance, 90.0)

    def test_turning_amount(self):
        time_s = np.arange(10) / 15.0
        positions = np.full((10, 32, 3), np.nan)
        angles = np.linspace(0.0, np.pi / 2.0, 10)
        for frame, angle in enumerate(angles):
            shoulder = np.array([np.cos(angle), 0.0, np.sin(angle)]) * 400.0
            positions[frame, SHOULDER_LEFT] = -shoulder / 2.0
            positions[frame, SHOULDER_RIGHT] = shoulder / 2.0
        total, _ = total_turning_degrees(positions, time_s, 0.2)
        self.assertAlmostEqual(total, 90.0, places=5)

    def test_alpha_shape_cube_volume(self):
        points = np.asarray([
            [0, 0, 0], [100, 0, 0], [0, 100, 0], [0, 0, 100],
            [100, 100, 0], [100, 0, 100], [0, 100, 100], [100, 100, 100],
            [50, 50, 50],
        ], dtype=float)
        shape = alpha_shape_3d(points, 1_000.0)
        self.assertAlmostEqual(shape["volume_mm3"], 1_000_000.0, delta=1.0)

    def test_butterworth_suppresses_tracking_jitter(self):
        time_s = np.arange(300) / 15.0
        slow_motion = 100.0 * np.sin(2.0 * np.pi * 0.5 * time_s)
        jitter = 20.0 * np.sin(2.0 * np.pi * 6.0 * time_s)
        values = np.column_stack((slow_motion + jitter, slow_motion, slow_motion))
        filtered = butterworth_filter(values, 15.0, 3.0, 4, 3)
        raw_error = np.sqrt(np.mean((values[:, 0] - slow_motion) ** 2))
        filtered_error = np.sqrt(np.mean((filtered[:, 0] - slow_motion) ** 2))
        self.assertLess(filtered_error, raw_error * 0.2)

    def test_five_second_speed_windows(self):
        time_s = np.arange(151) / 15.0
        pelvis = np.zeros((len(time_s), 3), dtype=float)
        pelvis[:, 0] = time_s * 200.0
        speed, windows = center_speed_and_windows(pelvis, time_s, 5.0, 0.2)
        np.testing.assert_allclose(speed[1:], 200.0)
        self.assertAlmostEqual(windows[0]["mean_speed_mm_s"], 200.0)
        self.assertAlmostEqual(windows[0]["speed_cv_percent"], 0.0)

    def test_bone_segment_sampling_fills_long_bone(self):
        positions = np.full((1, 32, 3), np.nan)
        positions[0, PELVIS] = [0.0, 0.0, 0.0]
        positions[0, 1] = [100.0, 0.0, 0.0]
        points = sample_bone_segments(positions, 30.0)
        self.assertEqual(len(points), 5)
        np.testing.assert_allclose(np.sort(points[:, 0]), [0, 25, 50, 75, 100])


if __name__ == "__main__":
    unittest.main()
