from contextlib import redirect_stdout
import csv
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2 as cv
import numpy as np

from simulation import random_rotation_frames, rotate_scene
from templateMatching import main


class TemplateMatcherTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(57)
        self.scene = rng.integers(0, 256, (180, 240), dtype=np.uint8)
        self.template = self.scene[60:100, 90:140].copy()
        self.bank = [('0.png', 0, self.template)]

    def test_normalized_correlation_and_squared_difference_locate_known_crop(self):
        for method in ('TM_CCOEFF_NORMED', 'TM_SQDIFF', 'TM_SQDIFF_NORMED'):
            with self.subTest(method=method):
                matcher = main.TemplateMatcher(self.bank, method)
                with patch.object(cv, 'imread', side_effect=AssertionError('Detector read a file')), \
                     patch.object(cv, 'imwrite', side_effect=AssertionError('Detector wrote a file')):
                    found = matcher.detect(self.scene)
                np.testing.assert_array_equal(found.corners.reshape(4, 2), [
                    (90, 60), (139, 60), (139, 99), (90, 99),
                ])
                self.assertEqual(found.template_name, '0.png')
                self.assertEqual(found.angle_degrees, 0)
                self.assertTrue(np.isfinite(found.score))

    def test_default_search_runs_only_sqdiff_once_per_template(self):
        matcher = main.TemplateMatcher(self.bank)
        with patch.object(cv, 'matchTemplate', wraps=cv.matchTemplate) as match:
            found = matcher.detect(self.scene)
        self.assertEqual(matcher.method_name, 'TM_SQDIFF')
        self.assertEqual(match.call_count, len(self.bank))
        self.assertTrue(all(call.args[2] == cv.TM_SQDIFF for call in match.call_args_list))
        np.testing.assert_array_equal(found.corners[0, 0], (90, 60))

    def test_prepared_context_bank_finds_rotated_target(self):
        matcher = main.TemplateMatcher.from_scene(
            self.scene, (115, 80), (50, 40), angle_step=90, method_name='TM_CCOEFF_NORMED',
        )
        self.assertEqual(len(matcher.rotated_templates), 4)
        rotated, matrix = rotate_scene(self.scene, 90)
        found = matcher.detect(rotated)
        expected_center = matrix @ np.array([115, 80, 1.0])
        detected_center = found.corners.reshape(4, 2).mean(axis=0)
        self.assertEqual(found.angle_degrees, 90)
        self.assertGreater(found.score, 0.99)
        np.testing.assert_allclose(detected_center, expected_center, atol=1)

    def test_scaled_bank_is_prepared_before_detection(self):
        matcher = main.TemplateMatcher.from_scene(
            self.scene, (115, 80), (50, 40), scale=0.5, angle_step=90,
            method_name='TM_CCOEFF_NORMED',
        )
        self.assertEqual(matcher.rotated_templates[0][2].shape, (20, 25))
        scene = cv.resize(self.scene, None, fx=0.5, fy=0.5, interpolation=cv.INTER_AREA)
        with patch.object(cv, 'warpAffine', side_effect=AssertionError('Detection rebuilt templates')), \
             patch.object(cv, 'resize', side_effect=AssertionError('Detection resized templates')):
            found = matcher.detect(scene)
        self.assertEqual(found.angle_degrees, 0)
        self.assertGreater(found.score, 0.99)

    def test_empty_unknown_and_oversized_templates_fail_clearly(self):
        with self.assertRaises(ValueError):
            main.TemplateMatcher([])
        with self.assertRaises(ValueError):
            main.TemplateMatcher(self.bank, 'not-a-method')
        matcher = main.TemplateMatcher(self.bank)
        with self.assertRaisesRegex(ValueError, 'larger'):
            matcher.detect(self.scene[:10, :10])
        with self.assertRaisesRegex(ValueError, 'same pixel type'):
            matcher.detect(self.scene.astype(np.float32))

    def test_invalid_bank_preparation_is_rejected(self):
        cases = [
            {'crop_size': (0, 40)}, {'crop_size': (50.5, 40)},
            {'scale': 0}, {'scale': float('nan')}, {'angle_step': 0},
            {'angle_step': float('inf')}, {'center': (float('nan'), 80)},
        ]
        for overrides in cases:
            with self.subTest(overrides=overrides):
                arguments = {'center': (115, 80), 'crop_size': (50, 40)}
                arguments.update(overrides)
                with self.assertRaises(ValueError):
                    main.TemplateMatcher.from_scene(self.scene, **arguments)


class SharedFrameIntegrationTests(unittest.TestCase):
    def test_supplied_frame_and_bank_do_not_reload_or_generate_a_scene(self):
        rng = np.random.default_rng(62)
        scene = rng.integers(0, 256, (100, 140), dtype=np.uint8)
        frame = next(random_rotation_frames(scene, angles=[90]))
        bank = main.TemplateMatcher.from_scene(
            scene, (50, 40), (20, 20), angle_step=90,
        ).rotated_templates
        with tempfile.TemporaryDirectory(prefix='template_frame_test_') as directory:
            comparison = Path(directory) / 'comparison.csv'
            validation = Path(directory) / 'validation.csv'
            with patch.object(main, 'COMPARISON_CSV', comparison), \
                 patch.object(main, 'PIXEL_VALIDATION_CSV', validation), \
                 patch.object(main, 'load_scene', side_effect=AssertionError('Frame reloaded')), \
                 patch.object(main, 'load_rotated_templates', side_effect=AssertionError('Bank reloaded')), \
                 patch.object(main, 'random_rotation_frames', side_effect=AssertionError('Supplied frame replaced')), \
                 patch.object(cv, 'imread', side_effect=AssertionError('Supplied frame read a file')), \
                 patch.object(cv, 'imwrite', return_value=True), \
                 patch.object(cv, 'matchTemplate', wraps=cv.matchTemplate) as match, \
                 redirect_stdout(io.StringIO()):
                main.TemplateMatching((50, 40), frame=frame, rotated_templates=bank, scale=1)
            with validation.open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['method'], 'TM_SQDIFF')
        self.assertEqual(match.call_count, len(bank))
        self.assertTrue(all(call.args[2] == cv.TM_SQDIFF for call in match.call_args_list))
        self.assertTrue(all(float(row['target_x']) == 60 and float(row['target_y']) == 70 for row in rows))
        self.assertTrue(all(float(row['elapsed_seconds']) >= 0 for row in rows))

    def test_batch_cli_preloads_once_and_replays_shared_seeded_frames(self):
        scene = np.arange(100 * 140, dtype=np.uint8).reshape(100, 140)
        bank = [('0.png', 0, scene[30:50, 50:70].copy())]
        with patch.object(main, 'get_template_center', return_value=(60, 40)), \
             patch.object(main, 'load_scene', return_value=scene) as load_scene, \
             patch.object(main, 'load_rotated_templates', return_value=bank) as load_bank, \
             patch.object(main, 'TemplateMatching') as match, \
             patch.object(main, 'write_method_statistics'), \
             patch.object(main, 'write_pixel_statistics'):
            status = main.main(['--runs', '3', '--seed', '42', '--scale', '1'])
        self.assertEqual(status, 0)
        self.assertEqual(load_scene.call_count, 1)
        self.assertEqual(load_bank.call_count, 1)
        self.assertEqual(match.call_count, 3)
        expected_frames = list(random_rotation_frames(scene, count=3, seed=42))
        for call, expected in zip(match.call_args_list, expected_frames):
            actual = call.kwargs['frame']
            self.assertEqual(actual.index, expected.index)
            self.assertEqual(actual.angle_degrees, expected.angle_degrees)
            np.testing.assert_array_equal(actual.image, expected.image)
            self.assertIs(call.kwargs['rotated_templates'], bank)
            self.assertEqual(call.kwargs['method_name'], 'TM_SQDIFF')

    def test_explicit_batch_angles_override_run_count(self):
        scene = np.zeros((100, 140), dtype=np.uint8)
        with patch.object(main, 'get_template_center', return_value=(60, 40)), \
             patch.object(main, 'load_scene', return_value=scene), \
             patch.object(main, 'load_rotated_templates', return_value=[('0.png', 0, scene[:20, :20])]), \
             patch.object(main, 'TemplateMatching') as match, \
             patch.object(main, 'write_method_statistics'), \
             patch.object(main, 'write_pixel_statistics'):
            status = main.main([
                '--runs', '1', '--angles', '0', '90', '180',
                '--method', 'TM_SQDIFF_NORMED',
            ])
        self.assertEqual(status, 0)
        self.assertEqual([call.kwargs['frame'].angle_degrees for call in match.call_args_list], [0, 90, 180])
        self.assertTrue(all(call.kwargs['method_name'] == 'TM_SQDIFF_NORMED' for call in match.call_args_list))


class StatisticsTests(unittest.TestCase):
    def test_fresh_single_method_csvs_produce_only_one_statistics_row(self):
        with tempfile.TemporaryDirectory(prefix='template_single_stats_') as directory:
            folder = Path(directory)
            comparison = folder / 'comparison.csv'
            validation = folder / 'validation.csv'
            method_statistics = folder / 'method_statistics.csv'
            pixel_statistics = folder / 'pixel_statistics.csv'
            with comparison.open('w', newline='', encoding='utf-8') as stream:
                writer = csv.DictWriter(stream, fieldnames=main.COMPARISON_FIELDS)
                writer.writeheader()
                writer.writerow({
                    'method': 'TM_SQDIFF', 'reference_accepted': 'true',
                    'validation_status': 'REFERENCE', 'elapsed_seconds': 0.001,
                })
            with validation.open('w', newline='', encoding='utf-8') as stream:
                writer = csv.DictWriter(stream, fieldnames=main.PIXEL_VALIDATION_FIELDS)
                writer.writeheader()
                writer.writerow({
                    'method': 'TM_SQDIFF', 'contains_target_pixel': True,
                    'target_box_distance_pixels': 0, 'elapsed_seconds': 0.001,
                })
            with patch.object(main, 'COMPARISON_CSV', comparison), \
                 patch.object(main, 'PIXEL_VALIDATION_CSV', validation), \
                 patch.object(main, 'STATISTICS_CSV', method_statistics), \
                 patch.object(main, 'PIXEL_STATISTICS_CSV', pixel_statistics), \
                 redirect_stdout(io.StringIO()):
                main.write_method_statistics()
                main.write_pixel_statistics()
            for path in (method_statistics, pixel_statistics):
                with path.open(newline='', encoding='utf-8') as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]['method'], 'TM_SQDIFF')
                self.assertEqual(float(rows[0]['mean_elapsed_seconds']), 0.001)


if __name__ == '__main__':
    unittest.main()
