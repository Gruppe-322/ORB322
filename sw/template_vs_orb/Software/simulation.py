"""Shared in-memory rotation frames for batch benchmarks and video playback.

Frame generation never sleeps, displays windows or reads/writes files. Consumers
choose playback pacing and measure their detector separately from simulation.
"""

from dataclasses import dataclass
import itertools
import math

import cv2 as cv
import numpy as np


@dataclass(frozen=True)
class RotationFrame:
    index: int
    timestamp_seconds: float
    angle_degrees: float
    image: np.ndarray
    matrix: np.ndarray


def _validate_scene(scene):
    if not isinstance(scene, np.ndarray) or scene.ndim not in (2, 3) or scene.size == 0:
        raise ValueError('The source scene must be a nonempty grayscale or color image.')


def _positive_count(value, name='count'):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < 1:
        raise ValueError(f'{name} must be a positive integer.')
    return int(value)


def rotate_scene(scene, angle_degrees):
    """Rotate an original scene on its fixed canvas, returning image and affine matrix."""
    _validate_scene(scene)
    if not np.isfinite(angle_degrees):
        raise ValueError('The rotation angle must be finite.')
    height, width = scene.shape[:2]
    matrix = cv.getRotationMatrix2D((width / 2, height / 2), float(angle_degrees), 1.0)
    return cv.warpAffine(scene, matrix, (width, height)), matrix


def transform_corners(corners, matrix):
    """Apply a frame's affine transform to reference points without changing them."""
    points = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
    affine = np.asarray(matrix, dtype=np.float64)
    if points.size == 0 or not np.isfinite(points).all():
        raise ValueError('Reference corners must contain finite points.')
    if affine.shape != (2, 3) or not np.isfinite(affine).all():
        raise ValueError('The affine matrix must have shape (2, 3) and finite values.')
    return cv.transform(points, affine)


def random_rotation_frames(scene, count=100, seed=0, angles=None):
    """Yield reproducible batch frames; explicit angles replace the random sequence.

    Batch timestamps are trial offsets (0, 1, ...), not wall-clock timestamps.
    Every frame is generated from the source scene, never the preceding frame.
    """
    _validate_scene(scene)
    count = _positive_count(count)
    if isinstance(seed, bool) or not isinstance(seed, (int, np.integer)) or seed < 0:
        raise ValueError('seed must be a non-negative integer.')
    if angles is None:
        sequence = np.random.default_rng(seed).uniform(0, 359, count)
    else:
        sequence = np.asarray(list(angles), dtype=np.float64)
        if sequence.ndim != 1 or len(sequence) == 0 or not np.isfinite(sequence).all():
            raise ValueError('angles must be a nonempty sequence of finite numbers.')
        sequence %= 360
    for index, angle in enumerate(sequence, start=1):
        image, matrix = rotate_scene(scene, float(angle))
        yield RotationFrame(index, float(index - 1), float(angle), image, matrix)


class RotationVideo:
    """A smooth video timeline sampled independently of detector processing speed."""

    def __init__(self, scene, fps=30.0, degrees_per_second=30.0, start_angle=0.0):
        _validate_scene(scene)
        if not np.isfinite(fps) or fps <= 0:
            raise ValueError('fps must be finite and positive.')
        if not np.isfinite(degrees_per_second) or not np.isfinite(start_angle):
            raise ValueError('Rotation speed and start angle must be finite.')
        self.scene = scene.copy()
        self.fps = float(fps)
        self.degrees_per_second = float(degrees_per_second)
        self.start_angle = float(start_angle) % 360

    def frame_at(self, timestamp_seconds, index=None):
        """Sample elapsed simulation time; this method performs no waiting."""
        if not np.isfinite(timestamp_seconds) or timestamp_seconds < 0:
            raise ValueError('timestamp_seconds must be finite and non-negative.')
        timestamp = float(timestamp_seconds)
        if index is None:
            position = timestamp * self.fps
            if not math.isfinite(position):
                raise ValueError('The timestamp is too large for this frame rate.')
            index = math.floor(position) + 1
        else:
            index = _positive_count(index, 'index')
        angle = (self.start_angle + timestamp * self.degrees_per_second) % 360
        if not math.isfinite(angle):
            raise ValueError('The timestamp is too large for this rotation speed.')
        image, matrix = rotate_scene(self.scene, angle)
        return RotationFrame(index, timestamp, angle, image, matrix)

    def frames(self, count=None):
        """Yield virtual video frames at exact 1/fps intervals, without sleeping."""
        indices = itertools.count(1) if count is None else range(1, _positive_count(count) + 1)
        for index in indices:
            yield self.frame_at((index - 1) / self.fps, index=index)
