import unittest

import numpy as np

from motion_analysis import (
    PELVIS, SHOULDER_LEFT, SHOULDER_RIGHT, alpha_shape_3d,
    build_parser, butterworth_filter, center_speed_and_windows,
    pelvis_centered_coordinates,
    sample_bone_segments, sensor_y_down_plot_coordinates, total_turning_degrees,
    summed_path_length, x_up_plot_coordinates, x_up_skeleton_segments,
)


class MotionAnalysisTests(unittest.TestCase):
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
        self.assertEqual(args.bone_sample_spacing_mm, 30.0)
        self.assertEqual(args.voxel_mm, 30.0)
        self.assertEqual(args.alpha_radius_mm, 100.0)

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
