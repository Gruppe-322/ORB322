"""Checks for shared-frame comparison and the meaning of reported metrics."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import compare
from simulation import random_rotation_frames, transform_corners


REFERENCE = np.float32([
    [100, 60], [140, 60], [140, 100], [100, 100],
]).reshape(4, 1, 2)


def summary_row(status='PASS', **changes):
    row = {
        'run': 1,
        'angle_degrees': 0.0,
        'detector': 'ORB',
        'status': status,
        'elapsed_seconds': 0.01,
        'polygon_iou': 0.8,
        'center_error_pixels': 0.5,
        'detected_angle_degrees': 2.0,
        'angle_error_degrees': 2.0,
        'pose_pass': status == 'PASS',
        'error': '',
    }
    row.update(changes)
    return row


class AngleTests(unittest.TestCase):
    def test_error_wraps_at_zero_and_uses_shortest_arc(self):
        for actual, expected, error in [
            (359, 1, 2), (1, 359, 2), (180, 0, 180),
            (-1, 361, 2), (720, 0, 0), (17.25, 15, 2.25),
        ]:
            with self.subTest(actual=actual, expected=expected):
                self.assertAlmostEqual(compare.angle_error_degrees(actual, expected), error)

    def test_orb_orientation_matches_the_simulator_coordinate_system(self):
        scene = np.zeros((160, 240), np.uint8)
        for frame in random_rotation_frames(scene, angles=[0, 30, 90, 180, 270, 359]):
            result = SimpleNamespace(corners=transform_corners(REFERENCE, frame.matrix))
            actual = compare.detected_angle_degrees('ORB', result)
            self.assertIsNotNone(actual)
            self.assertLess(compare.angle_error_degrees(actual, frame.angle_degrees), 0.0001)

    def test_template_orientation_comes_from_selected_bank_entry(self):
        result = SimpleNamespace(corners=REFERENCE, angle_degrees=355.0)
        self.assertEqual(compare.detected_angle_degrees('Template', result), 355.0)

    def test_missing_or_invalid_orientation_has_no_numeric_value(self):
        for name, result in [
            ('ORB', None),
            ('ORB', SimpleNamespace(corners=np.zeros((4, 1, 2), np.float32))),
            ('ORB', SimpleNamespace(corners=np.full((4, 1, 2), np.nan))),
            ('Template', None),
            ('Template', SimpleNamespace(angle_degrees=float('nan'))),
        ]:
            with self.subTest(name=name, result=result):
                self.assertIsNone(compare.detected_angle_degrees(name, result))


class MeasurementTests(unittest.TestCase):
    def setUp(self):
        self.scene = np.zeros((160, 240), np.uint8)

    def test_both_detectors_receive_identical_frames_and_failed_attempt_is_retained(self):
        frames = list(random_rotation_frames(self.scene, angles=[0, 45, 180]))
        mapped = {id(frame.image): frame for frame in frames}
        received = {'ORB': [], 'Template': []}

        class Detector:
            def __init__(self, name):
                self.name = name

            def detect(self, image):
                frame = mapped[id(image)]
                received[self.name].append(frame.index)
                if self.name == 'ORB' and frame.index == 1:
                    raise RuntimeError('intentional detection failure')
                return SimpleNamespace(
                    corners=transform_corners(REFERENCE, frame.matrix),
                    angle_degrees=frame.angle_degrees,
                )

        detectors = {name: Detector(name) for name in received}
        rows = [
            compare.measure_detection(name, detector, frame, REFERENCE)
            for frame in frames for name, detector in detectors.items()
        ]
        self.assertEqual(received['ORB'], [1, 2, 3])
        self.assertEqual(received['ORB'], received['Template'])
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[0]['status'], 'NOT_FOUND')
        self.assertIn('intentional detection failure', rows[0]['error'])
        self.assertFalse(rows[0]['pose_pass'])
        self.assertIsNone(rows[0]['angle_error_degrees'])
        self.assertTrue(all(row['status'] == 'PASS' for row in rows[1:]))
        for index in range(0, len(rows), 2):
            self.assertEqual(rows[index]['run'], rows[index + 1]['run'])
            self.assertEqual(rows[index]['angle_degrees'], rows[index + 1]['angle_degrees'])
        summary = {row['detector']: row for row in compare.summarize(rows)}
        self.assertEqual(summary['ORB']['trials'], 3)
        self.assertEqual(summary['ORB']['passes'], 2)
        self.assertEqual(summary['ORB']['not_found'], 1)
        self.assertEqual(summary['Template']['passes'], 3)

    def test_pose_requires_both_center_and_angle_tolerances(self):
        frame = next(random_rotation_frames(self.scene, angles=[0]))
        cases = [
            (0.0, 0.0, True),
            (6.0, 0.0, False),
            (0.0, 6.0, False),
        ]
        for offset, angle, pose_pass in cases:
            with self.subTest(offset=offset, angle=angle):
                detector = SimpleNamespace(detect=lambda image: SimpleNamespace(
                    corners=REFERENCE + np.float32([offset, 0]), angle_degrees=angle,
                ))
                row = compare.measure_detection('Template', detector, frame, REFERENCE)
                self.assertEqual(row['status'], 'PASS')
                self.assertEqual(row['pose_pass'], pose_pass)

    def test_validation_and_geometry_are_outside_detection_timing(self):
        frame = next(random_rotation_frames(self.scene, angles=[0]))
        timing = {'active': False, 'calls': 0}
        actual_validate = compare.validate_detection

        def clock():
            timing['active'] = not timing['active']
            timing['calls'] += 1
            return float(timing['calls'])

        def detect(image):
            self.assertTrue(timing['active'])
            return SimpleNamespace(corners=REFERENCE.copy())

        def validate(*args, **kwargs):
            self.assertFalse(timing['active'])
            return actual_validate(*args, **kwargs)

        with patch.object(compare, 'perf_counter', clock), \
             patch.object(compare, 'validate_detection', validate):
            row = compare.measure_detection('ORB', SimpleNamespace(detect=detect), frame, REFERENCE)
        self.assertEqual(timing['calls'], 2)
        self.assertFalse(timing['active'])
        self.assertEqual(row['elapsed_seconds'], 1.0)


class SummaryTests(unittest.TestCase):
    def test_visibility_denominator_and_all_attempt_timings_are_explicit(self):
        rows = [
            summary_row(elapsed_seconds=0.01),
            summary_row('WRONG_LOCATION', elapsed_seconds=0.02, polygon_iou=0.1,
                        center_error_pixels=100.0, angle_error_degrees=150.0),
            summary_row('NOT_FOUND', elapsed_seconds=0.03, polygon_iou=0.0,
                        center_error_pixels=None, angle_error_degrees=None),
            summary_row('OUT_OF_FRAME', elapsed_seconds=0.04, polygon_iou=0.0,
                        center_error_pixels=None, angle_error_degrees=None),
        ]
        result = compare.summarize(rows)[0]
        self.assertEqual(result['trials'], 4)
        self.assertEqual(result['visible_trials'], 3)
        self.assertEqual(result['passes'], 1)
        self.assertEqual(result['success_rate_percent'], 25.0)
        self.assertAlmostEqual(result['visible_success_rate_percent'], 100 / 3)
        self.assertEqual(result['pose_passes'], 1)
        self.assertAlmostEqual(result['pose_success_rate_percent'], 100 / 3)
        for field in ('not_found', 'out_of_frame', 'wrong_location'):
            self.assertEqual(result[field], 1)
        self.assertAlmostEqual(result['mean_detection_ms'], 25.0)
        self.assertAlmostEqual(result['median_detection_ms'], 25.0)
        self.assertGreaterEqual(result['p95_detection_ms'], 35.0)
        self.assertLessEqual(result['p95_detection_ms'], 40.0)
        self.assertAlmostEqual(result['detection_hz'], 40.0)
        self.assertAlmostEqual(result['mean_iou_visible'], 0.3)
        self.assertEqual(result['error_samples'], 1)
        self.assertEqual(result['mean_center_error_px'], 0.5)
        self.assertEqual(result['mean_angle_error_deg'], 2.0)

    def test_error_distribution_only_uses_passes_with_finite_paired_errors(self):
        result = compare.summarize([
            summary_row(center_error_pixels=1.0, angle_error_degrees=2.0),
            summary_row(center_error_pixels=3.0, angle_error_degrees=4.0),
            summary_row(center_error_pixels=float('nan'), angle_error_degrees=6.0),
            summary_row('WRONG_LOCATION', center_error_pixels=1000.0, angle_error_degrees=170.0),
        ])[0]
        self.assertEqual(result['passes'], 3)
        self.assertEqual(result['error_samples'], 2)
        self.assertEqual(result['mean_center_error_px'], 2.0)
        self.assertEqual(result['median_center_error_px'], 2.0)
        self.assertEqual(result['mean_angle_error_deg'], 3.0)
        self.assertEqual(result['median_angle_error_deg'], 3.0)

    def test_missing_observations_are_not_reported_as_perfect_zero_error(self):
        result = compare.summarize([
            summary_row('OUT_OF_FRAME', center_error_pixels=None, angle_error_degrees=None),
        ])[0]
        self.assertEqual(result['visible_trials'], 0)
        self.assertIsNone(result['visible_success_rate_percent'])
        self.assertIsNone(result['mean_iou_visible'])
        self.assertEqual(result['error_samples'], 0)
        for field in (
            'mean_center_error_px', 'median_center_error_px', 'p95_center_error_px',
            'mean_angle_error_deg', 'median_angle_error_deg', 'p95_angle_error_deg',
        ):
            self.assertIsNone(result[field])


if __name__ == '__main__':
    unittest.main()
