from contextlib import redirect_stdout
import csv
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2 as cv
import numpy as np

from orb import main


def corners(points):
    return np.asarray(points, dtype=np.float32).reshape(4, 1, 2)


def detection(points):
    return main.DetectionResult(corners(points), 20, 18, 0.001)


class ReferenceTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(123)
        self.scene = rng.integers(0, 256, (180, 240), dtype=np.uint8)
        self.template = self.scene[57:107, 83:143].copy()
        self.expected = corners([(83, 57), (142, 57), (142, 106), (83, 106)])

    def test_reference_finds_known_crop_independently_of_orb(self):
        with patch.object(main, 'ORBDetector', side_effect=AssertionError('Oracle used ORB')):
            actual, score = main.reference_corners(self.scene, self.template)
        np.testing.assert_allclose(actual, self.expected)
        self.assertGreater(score, 0.999)

    def test_explicit_reference_does_not_run_template_matching(self):
        with patch.object(cv, 'matchTemplate', side_effect=AssertionError('Explicit reference searched')):
            actual, score = main.reference_corners(
                self.scene, self.template, top_left=(83, 57)
            )
        np.testing.assert_allclose(actual, self.expected)
        self.assertIsNone(score)

    def test_untrusted_reference_is_rejected(self):
        rng = np.random.default_rng(456)
        unrelated = rng.integers(0, 256, self.template.shape, dtype=np.uint8)
        with self.assertRaises((ValueError, RuntimeError)):
            main.reference_corners(self.scene, unrelated, min_score=0.9)

    def test_uniform_template_cannot_create_a_false_reference(self):
        with self.assertRaises((ValueError, RuntimeError)):
            main.reference_corners(self.scene, np.full_like(self.template, 100))

    def test_template_larger_than_scene_is_rejected(self):
        with self.assertRaises((ValueError, RuntimeError)):
            main.reference_corners(self.scene[:20, :20], self.template)

    def test_explicit_reference_must_fit_inside_source(self):
        for top_left in [(-1, 57), (83, -1), (200, 57), (83, 150)]:
            with self.subTest(top_left=top_left):
                with self.assertRaises((ValueError, RuntimeError)):
                    main.reference_corners(self.scene, self.template, top_left=top_left)


class RotationTests(unittest.TestCase):
    def test_right_angle_rotations_match_analytical_coordinates(self):
        scene = np.zeros((80, 120), dtype=np.uint8)
        scene[20, 40] = 255
        original = scene.copy()
        source = corners([(40, 20), (70, 20), (70, 50), (40, 50)])
        cases = [
            (90, [(40, 60), (40, 30), (70, 30), (70, 60)], (60, 40)),
            (180, [(80, 60), (50, 60), (50, 30), (80, 30)], (60, 80)),
        ]
        for angle, expected_points, expected_pixel in cases:
            with self.subTest(angle=angle):
                rotated, matrix = main.rotate_scene(scene, angle)
                self.assertEqual(rotated.shape, scene.shape)
                self.assertEqual(rotated.dtype, scene.dtype)
                self.assertEqual(rotated[expected_pixel], 255)
                actual = main.transform_corners(source, matrix)
                np.testing.assert_allclose(actual, corners(expected_points), atol=1e-5)
        np.testing.assert_array_equal(scene, original)


class ValidationTests(unittest.TestCase):
    def setUp(self):
        self.points = [(40, 30), (80, 30), (80, 60), (40, 60)]
        self.expected = corners(self.points)
        self.scene_shape = (100, 150)

    def validate(self, result):
        return main.validate_detection(result, self.expected, self.scene_shape)

    def test_correct_detection_passes_with_exact_metrics(self):
        result = self.validate(detection(self.points))
        self.assertEqual(result.status, 'PASS')
        self.assertTrue(result.found)
        self.assertAlmostEqual(result.iou, 1)
        self.assertAlmostEqual(result.center_error_pixels, 0)
        self.assertAlmostEqual(result.max_corner_error_pixels, 0)

    def test_small_localization_error_is_measured(self):
        shifted = np.asarray(self.points) + (2, 0)
        result = self.validate(detection(shifted))
        self.assertTrue(result.found)
        self.assertAlmostEqual(result.iou, 38 / 42, places=5)
        self.assertAlmostEqual(result.center_error_pixels, 2)
        self.assertAlmostEqual(result.max_corner_error_pixels, 2)

    def test_wrong_region_is_rejected(self):
        result = self.validate(detection(np.asarray(self.points) + (50, 0)))
        self.assertEqual(result.status, 'WRONG_LOCATION')
        self.assertFalse(result.found)
        self.assertAlmostEqual(result.iou, 0)

    def test_enclosing_target_is_insufficient_for_oversized_box(self):
        result = self.validate(detection([(0, 0), (149, 0), (149, 99), (0, 99)]))
        self.assertEqual(result.status, 'WRONG_LOCATION')
        self.assertFalse(result.found)
        self.assertLess(result.iou, 0.5)

    def test_degenerate_crossed_and_nonfinite_boxes_are_rejected(self):
        malformed = [
            [(40, 30), (80, 60), (80, 30), (40, 60)],
            [(40, 30), (40, 30), (40, 30), (40, 30)],
            [(40, 30), (80, 30), (float('nan'), 60), (40, 60)],
            [(40, 30), (80, 30), (float('inf'), 60), (40, 60)],
        ]
        for points in malformed:
            with self.subTest(points=points):
                result = self.validate(detection(points))
                self.assertEqual(result.status, 'WRONG_LOCATION')
                self.assertFalse(result.found)

    def test_missing_detection_is_a_failed_attempt(self):
        result = self.validate(None)
        self.assertEqual(result.status, 'NOT_FOUND')
        self.assertFalse(result.found)

    def test_cropped_target_is_distinguished_from_failed_detection(self):
        expected = self.expected - np.array([[[50, 0]]], dtype=np.float32)
        result = main.validate_detection(None, expected, self.scene_shape)
        self.assertEqual(result.status, 'OUT_OF_FRAME')
        self.assertFalse(result.found)


class RealDetectorTests(unittest.TestCase):
    def test_rotated_textured_target_matches_independent_ground_truth(self):
        rng = np.random.default_rng(7)
        scene = rng.integers(0, 256, (900, 1100), dtype=np.uint8)
        scene = cv.GaussianBlur(scene, (5, 5), 0)
        template = scene[280:560, 390:700].copy()
        detector = main.ORBDetector(template)
        reference = corners([(390, 280), (699, 280), (699, 559), (390, 559)])
        rotated, matrix = main.rotate_scene(scene, 25)
        expected = main.transform_corners(reference, matrix)
        result = detector.detect(rotated)
        validation = main.validate_detection(result, expected, rotated.shape)
        self.assertTrue(validation.found, validation)
        self.assertGreater(validation.iou, 0.9)
        self.assertLess(validation.max_corner_error_pixels, 4)
        self.assertGreaterEqual(result.inliers, 10)


class BenchmarkOutputTests(unittest.TestCase):
    def test_failed_rotation_is_logged_and_later_trials_still_save_outputs(self):
        rng = np.random.default_rng(8)
        scene = rng.integers(0, 256, (256, 320), dtype=np.uint8)
        template = scene[60:180, 80:200].copy()
        reference = corners([(80, 60), (199, 60), (199, 179), (80, 179)])
        _, last_matrix = main.rotate_scene(scene, 60)
        last_corners = main.transform_corners(reference, last_matrix)
        results = [
            main.DetectionResult(reference, 20, 18, 0.0),
            main.DetectionError('synthetic missing match', 0.0, good_matches=3),
            main.DetectionResult(last_corners, 20, 18, 0.0),
        ]
        timing = {'active': False, 'clock_calls': 0}
        detections = iter(results)
        frame_source = main.random_rotation_frames

        def untimed_frames(*args, **kwargs):
            self.assertFalse(timing['active'], 'Frame source was created inside the timer')
            frames = iter(frame_source(*args, **kwargs))
            while True:
                self.assertFalse(timing['active'], 'Frame generation ran inside the timer')
                try:
                    frame = next(frames)
                except StopIteration:
                    return
                yield frame

        def clock():
            timing['active'] = not timing['active']
            timing['clock_calls'] += 1
            return float(timing['clock_calls'])

        def measured_detection(image):
            self.assertTrue(timing['active'], 'Detector ran outside the measured interval')
            result = next(detections)
            if isinstance(result, Exception):
                raise result
            return result

        def untimed(function):
            def call(*args, **kwargs):
                self.assertFalse(timing['active'], f'{function.__name__} ran inside the measured interval')
                return function(*args, **kwargs)
            return call

        with tempfile.TemporaryDirectory(prefix='orb_rotation_test_') as directory:
            folder = Path(directory)
            scene_path = folder / 'scene.png'
            template_path = folder / 'template.png'
            output_dir = folder / 'outputs'
            last_image = folder / 'last.png'
            self.assertTrue(cv.imwrite(str(scene_path), scene))
            self.assertTrue(cv.imwrite(str(template_path), template))
            arguments = [
                'orb/main.py', '--scene', str(scene_path),
                '--template', str(template_path), '--scale', '1', '--warmup', '0',
                '--angles', '0', '30', '60', '--reference-top-left', '80', '60',
                '--output-dir', str(output_dir), '--output', str(last_image),
            ]
            with patch.object(sys, 'argv', arguments), \
                 patch.object(main.ORBDetector, 'detect', side_effect=measured_detection) as detector, \
                 patch.object(main, 'perf_counter', clock), \
                 patch.object(main, 'load_image', untimed(main.load_image)), \
                 patch.object(main, 'reference_corners', untimed(main.reference_corners)), \
                 patch.object(main, 'random_rotation_frames', side_effect=untimed_frames) as source, \
                 patch.object(main, 'validate_detection', untimed(main.validate_detection)), \
                 patch.object(main, 'save_trial_result', untimed(main.save_trial_result)), \
                 patch.object(cv, 'imwrite', untimed(cv.imwrite)), \
                 redirect_stdout(io.StringIO()):
                exit_code = main.main()

            self.assertEqual(exit_code, 1)
            self.assertEqual(detector.call_count, 3)
            self.assertEqual(source.call_count, 1)
            self.assertEqual(source.call_args.kwargs['angles'], [0, 30, 60])
            self.assertEqual(timing['clock_calls'], 6)
            self.assertFalse(timing['active'])
            self.assertEqual(len(list(output_dir.glob('*.png'))), 3)
            self.assertTrue(last_image.is_file())
            with (output_dir / 'validation.csv').open(newline='', encoding='utf-8') as csv_file:
                rows = list(csv.DictReader(csv_file))
            self.assertEqual(len(rows), 3)
            self.assertEqual([row['status'] for row in rows], ['PASS', 'NOT_FOUND', 'PASS'])
            self.assertEqual([float(row['angle_degrees']) for row in rows], [0, 30, 60])
            self.assertIn('synthetic missing match', rows[1]['error'])
            for row in rows:
                image_path = Path(row['output_image'])
                if not image_path.is_absolute():
                    image_path = output_dir / image_path
                self.assertTrue(image_path.is_file())
                output = cv.imread(str(image_path))
                self.assertIsNotNone(output)
                self.assertEqual(output.shape[:2], scene.shape)
                self.assertGreaterEqual(float(row['elapsed_seconds']), 0)


class LiveEntryTests(unittest.TestCase):
    def test_live_mode_delegates_to_shared_player_without_batch_io(self):
        from unittest.mock import Mock

        player = Mock(return_value=0)
        arguments = [
            'orb/main.py', '--live', '--headless', '--frames', '3',
            '--scale', '0.15', '--fps', '24', '--degrees-per-second', '12',
        ]
        with patch.object(sys, 'argv', arguments), \
             patch.dict(sys.modules, {'live': SimpleNamespace(main=player)}), \
             patch.object(main, 'run_benchmark', side_effect=AssertionError('Live mode ran batch benchmark')):
            self.assertEqual(main.main(), 0)
        forwarded = player.call_args.args[0]
        self.assertEqual(forwarded[forwarded.index('--detector') + 1], 'orb')
        self.assertEqual(forwarded[forwarded.index('--scale') + 1], '0.15')
        self.assertEqual(forwarded[forwarded.index('--fps') + 1], '24.0')
        self.assertEqual(forwarded[forwarded.index('--degrees-per-second') + 1], '12.0')
        self.assertIn('--headless', forwarded)
        self.assertEqual(forwarded[forwarded.index('--frames') + 1], '3')


if __name__ == '__main__':
    unittest.main()
