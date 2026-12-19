import itertools
import unittest

import numpy as np

from simulation import RotationVideo, random_rotation_frames, rotate_scene, transform_corners


class SharedRotationTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(1)
        self.scene = rng.integers(0, 256, (80, 120), dtype=np.uint8)

    def test_batch_seed_produces_identical_frames_for_both_consumers(self):
        orb_frames = list(random_rotation_frames(self.scene, count=4, seed=9))
        template_frames = list(random_rotation_frames(self.scene, count=4, seed=9))
        self.assertEqual([frame.index for frame in orb_frames], [1, 2, 3, 4])
        self.assertEqual([frame.timestamp_seconds for frame in orb_frames], [0, 1, 2, 3])
        self.assertNotEqual(orb_frames[0].angle_degrees, orb_frames[1].angle_degrees)
        for first, second in zip(orb_frames, template_frames):
            self.assertEqual(first.angle_degrees, second.angle_degrees)
            np.testing.assert_array_equal(first.image, second.image)
            np.testing.assert_array_equal(first.matrix, second.matrix)

    def test_explicit_angles_override_trial_count_and_wrap(self):
        frames = list(random_rotation_frames(self.scene, count=100, angles=[0, 450, -180]))
        self.assertEqual([frame.angle_degrees for frame in frames], [0, 90, 180])
        self.assertEqual(len(frames), 3)

    def test_analytical_right_angle_geometry_and_image_agree(self):
        scene = np.zeros_like(self.scene)
        scene[20, 40] = 255
        rotated, matrix = rotate_scene(scene, 90)
        corners = np.float32([[40, 20], [70, 20], [70, 50], [40, 50]]).reshape(4, 1, 2)
        expected = np.float32([[40, 60], [40, 30], [70, 30], [70, 60]]).reshape(4, 1, 2)
        np.testing.assert_allclose(transform_corners(corners, matrix), expected, atol=1e-5)
        self.assertEqual(rotated[60, 40], 255)
        self.assertEqual(rotated.shape, scene.shape)

    def test_batch_does_not_modify_or_accumulate_blur_in_source(self):
        original = self.scene.copy()
        frames = list(random_rotation_frames(self.scene, angles=[15, 30, 15]))
        np.testing.assert_array_equal(self.scene, original)
        np.testing.assert_array_equal(frames[0].image, frames[2].image)

    def test_invalid_batch_configuration_is_rejected(self):
        for options in ({'count': 0}, {'count': 1.5}, {'seed': -1}, {'seed': 1.5},
                        {'angles': []}, {'angles': [float('nan')]}, {'angles': [[1, 2]]}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                list(random_rotation_frames(self.scene, **options))


class VideoTests(unittest.TestCase):
    def setUp(self):
        self.scene = np.random.default_rng(3).integers(0, 256, (80, 120, 3), dtype=np.uint8)

    def test_video_has_smooth_exact_frame_timeline(self):
        frames = list(RotationVideo(self.scene, fps=30, degrees_per_second=60, start_angle=10).frames(4))
        self.assertEqual([frame.index for frame in frames], [1, 2, 3, 4])
        np.testing.assert_allclose([frame.timestamp_seconds for frame in frames], [0, 1 / 30, 2 / 30, 3 / 30])
        np.testing.assert_allclose([frame.angle_degrees for frame in frames], [10, 12, 14, 16])
        self.assertTrue(all(frame.image.shape == self.scene.shape for frame in frames))

    def test_arbitrary_elapsed_time_is_independent_of_sampling_speed(self):
        video = RotationVideo(self.scene, fps=30, degrees_per_second=40, start_angle=350)
        first = video.frame_at(2)
        video.frame_at(0.5)
        again = video.frame_at(2)
        self.assertEqual(first.index, 61)
        self.assertEqual(first.angle_degrees, 70)
        np.testing.assert_array_equal(first.image, again.image)

    def test_reverse_rotation_and_unbounded_frames(self):
        video = RotationVideo(self.scene, fps=2, degrees_per_second=-90, start_angle=0)
        frames = list(itertools.islice(video.frames(), 3))
        self.assertEqual([frame.angle_degrees for frame in frames], [0, 315, 270])

    def test_video_keeps_original_source_snapshot(self):
        original = self.scene.copy()
        video = RotationVideo(self.scene)
        self.scene[:] = 0
        video.frame_at(1)
        np.testing.assert_array_equal(video.frame_at(0).image, original)

    def test_invalid_video_configuration_and_time_are_rejected(self):
        for options in ({'fps': 0}, {'fps': float('inf')}, {'degrees_per_second': float('nan')},
                        {'start_angle': float('inf')}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                RotationVideo(self.scene, **options)
        video = RotationVideo(self.scene)
        for timestamp in (-1, float('nan'), float('inf')):
            with self.subTest(timestamp=timestamp), self.assertRaises(ValueError):
                video.frame_at(timestamp)
        for count in (0, -1, 1.5):
            with self.subTest(count=count), self.assertRaises(ValueError):
                list(video.frames(count))


if __name__ == '__main__':
    unittest.main()
