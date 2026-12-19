import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import statistics
import sys
from time import perf_counter

import cv2 as cv
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from simulation import random_rotation_frames, rotate_scene, transform_corners

DEFAULT_SCENE = SCRIPT_DIR / 'denmark.png'
DEFAULT_TEMPLATE = SCRIPT_DIR / 'egeholm.png'
DEFAULT_OUTPUT = SCRIPT_DIR / 'orb_result.png'
DEFAULT_SCALE = 0.15
MAX_FEATURES = 5000
MATCH_RATIO = 0.75
RANSAC_REPROJECTION_THRESHOLD = 5.0
VALIDATION_FIELDS = [
    'run', 'angle_degrees', 'status', 'found', 'elapsed_seconds', 'feature_seconds',
    'good_matches', 'inliers', 'expected_center_x', 'expected_center_y',
    'detected_center_x', 'detected_center_y', 'center_error_pixels',
    'max_corner_error_pixels', 'polygon_iou', 'reference_score',
    'expected_corners', 'detected_corners', 'output_image', 'error',
]


@dataclass
class DetectionResult:
    corners: np.ndarray
    good_matches: int
    inliers: int
    feature_seconds: float


class DetectionError(RuntimeError):
    def __init__(self, message, feature_seconds, good_matches=0, inliers=0):
        super().__init__(message)
        self.feature_seconds = feature_seconds
        self.good_matches = good_matches
        self.inliers = inliers


@dataclass
class ValidationResult:
    status: str
    iou: float = 0.0
    center_error_pixels: float | None = None
    max_corner_error_pixels: float | None = None
    reason: str = ''

    @property
    def found(self):
        return self.status == 'PASS'


class ORBDetector:
    """Prepare a fixed template once, then locate it in in-memory scenes."""

    def __init__(self, template):
        self.orb = cv.ORB_create(nfeatures=MAX_FEATURES)
        if min(template.shape[:2]) < 64:
            # The default 31-pixel border leaves no features in a 33 x 22 crop.
            self.orb.setEdgeThreshold(5)
            self.orb.setPatchSize(15)
        self.matcher = cv.BFMatcher(cv.NORM_HAMMING)
        self.template_keypoints, self.template_descriptors = self.orb.detectAndCompute(
            template, None
        )
        if self.template_descriptors is None or len(self.template_keypoints) < 4:
            raise RuntimeError(
                'ORB needs at least 4 template features. Use a larger or more '
                'textured template; very small templates may have no ORB features.'
            )

        height, width = template.shape[:2]
        self.template_corners = np.float32([
            [0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1],
        ]).reshape(-1, 1, 2)

    def detect(self, scene):
        """Features, descriptor matching and RANSAC only; no file I/O or drawing."""
        feature_start = perf_counter()
        scene_keypoints, scene_descriptors = self.orb.detectAndCompute(scene, None)
        feature_seconds = perf_counter() - feature_start
        if scene_descriptors is None or len(scene_keypoints) < 4:
            raise DetectionError(
                'ORB could not find enough features in the scene.', feature_seconds
            )

        candidate_matches = self.matcher.knnMatch(
            self.template_descriptors, scene_descriptors, k=2
        )
        good_matches = [
            pair[0]
            for pair in candidate_matches
            if len(pair) == 2
            if pair[0].distance < MATCH_RATIO * pair[1].distance
        ]
        if len(good_matches) < 4:
            raise DetectionError(
                f'Only {len(good_matches)} reliable ORB matches found; at least 4 '
                'are needed to locate the island.', feature_seconds, len(good_matches)
            )

        template_points = np.float32([
            self.template_keypoints[match.queryIdx].pt for match in good_matches
        ]).reshape(-1, 1, 2)
        scene_points = np.float32([
            scene_keypoints[match.trainIdx].pt for match in good_matches
        ]).reshape(-1, 1, 2)
        homography, inlier_mask = cv.findHomography(
            template_points, scene_points, cv.RANSAC, RANSAC_REPROJECTION_THRESHOLD,
        )
        if homography is None or inlier_mask is None:
            raise DetectionError(
                'Could not calculate a reliable island location.',
                feature_seconds, len(good_matches),
            )

        inlier_count = int(inlier_mask.sum())
        if inlier_count < 4:
            raise DetectionError(
                f'Only {inlier_count} ORB matches agree on the island location.',
                feature_seconds, len(good_matches), inlier_count,
            )

        scene_corners = cv.perspectiveTransform(self.template_corners, homography)
        if not np.isfinite(scene_corners).all():
            raise DetectionError(
                'The calculated island location is not finite.',
                feature_seconds, len(good_matches), inlier_count,
            )

        return DetectionResult(
            scene_corners, len(good_matches), inlier_count, feature_seconds
        )


def load_image(path, scale=1.0):
    image = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f'Could not read image: {path}')
    return resize_image(image, scale)


def resize_image(image, scale):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('Image scale must be finite and positive.')
    if scale != 1.0:
        if round(image.shape[1] * scale) < 1 or round(image.shape[0] * scale) < 1:
            raise ValueError(f'Scale {scale} makes the image smaller than one pixel.')
        image = cv.resize(image, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    return image


def reference_corners(scene, template, top_left=None, min_score=0.9):
    """Establish the unrotated reference independently of the ORB detector."""
    height, width = template.shape[:2]
    scene_height, scene_width = scene.shape[:2]
    if height > scene_height or width > scene_width:
        raise ValueError('The reference template is larger than the scene.')
    score = None
    if top_left is None:
        if float(np.std(template)) < 1e-6:
            raise ValueError('An untextured template cannot establish a reliable reference.')
        response = cv.matchTemplate(scene, template, cv.TM_CCOEFF_NORMED)
        _, score, _, top_left = cv.minMaxLoc(response)
        if not np.isfinite(score) or score < min_score:
            raise ValueError(
                f'Reference match score {score:.3f} is below {min_score:.3f}. '
                'Provide a verified --reference-top-left X Y in original pixels.'
            )
    x, y = top_left
    if not np.isfinite([x, y]).all() or x < 0 or y < 0 or x + width > scene_width or y + height > scene_height:
        raise ValueError('The reference template rectangle must lie inside the original scene.')
    corners = np.float32([
        [x, y], [x + width - 1, y],
        [x + width - 1, y + height - 1], [x, y + height - 1],
    ]).reshape(-1, 1, 2)
    return corners, score


def validate_detection(detection, expected_corners, scene_shape, min_iou=0.5):
    """Require a real target-sized overlap, not just enough RANSAC inliers."""
    expected = np.asarray(expected_corners, dtype=np.float32).reshape(4, 2)
    height, width = scene_shape[:2]
    if (expected < 0).any() or (expected[:, 0] > width - 1).any() or (expected[:, 1] > height - 1).any():
        return ValidationResult('OUT_OF_FRAME', reason='The rotated target is not fully visible.')
    if detection is None:
        return ValidationResult('NOT_FOUND', reason='ORB did not return a location.')

    detected = np.asarray(detection.corners, dtype=np.float32).reshape(4, 2)
    if not np.isfinite(detected).all() or np.abs(detected).max() > 1e6 * max(height, width):
        return ValidationResult('WRONG_LOCATION', reason='Invalid detected coordinates.')
    center_error = float(np.linalg.norm(detected.mean(axis=0) - expected.mean(axis=0)))
    corner_error = float(np.linalg.norm(detected - expected, axis=1).max())
    if not cv.isContourConvex(detected) or cv.contourArea(detected) < 1e-6:
        return ValidationResult(
            'WRONG_LOCATION', center_error_pixels=center_error,
            max_corner_error_pixels=corner_error, reason='The detected polygon is degenerate or nonconvex.',
        )

    intersection, _ = cv.intersectConvexConvex(expected, detected)
    union = cv.contourArea(expected) + cv.contourArea(detected) - intersection
    iou = max(0.0, min(1.0, float(intersection / union))) if union > 0 else 0.0
    expected_center = tuple(float(value) for value in expected.mean(axis=0))
    contains_center = cv.pointPolygonTest(detected, expected_center, False) >= 0
    passed = contains_center and iou >= min_iou
    return ValidationResult(
        'PASS' if passed else 'WRONG_LOCATION', iou, center_error, corner_error,
        '' if passed else f'Expected center contained: {contains_center}; IoU {iou:.3f} < required {min_iou:.3f} or center missed.',
    )


def save_trial_result(scene, detection, expected, validation, output_path, run, angle, elapsed, error=''):
    result = cv.cvtColor(scene, cv.COLOR_GRAY2BGR)
    limit = 4 * max(scene.shape[:2])
    expected_polygon = np.rint(expected).astype(np.int32)
    cv.polylines(result, [expected_polygon], True, (0, 200, 0), 2)
    center = tuple(np.rint(expected.reshape(4, 2).mean(axis=0)).astype(int))
    cv.drawMarker(result, center, (0, 200, 0), cv.MARKER_CROSS, 9, 1)
    if detection is not None and np.isfinite(detection.corners).all():
        polygon = np.rint(np.clip(detection.corners, -limit, limit)).astype(np.int32)
        cv.polylines(result, [polygon], True, (0, 180, 255), 1)
    color = (0, 220, 0) if validation.found else (0, 0, 255)
    lines = [
        f'Run {run}: {angle:.2f} deg - {validation.status}',
        f'IoU {validation.iou:.3f} | detection {elapsed * 1000:.2f} ms',
        'Green: expected | orange: ORB',
    ]
    if validation.center_error_pixels is not None:
        lines.append(f'Center error {validation.center_error_pixels:.2f} px')
    if error:
        lines.append(error)
    for index, line in enumerate(lines):
        position = (8, 18 + index * 17)
        cv.putText(result, line, position, cv.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3)
        cv.putText(result, line, position, cv.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
    if not cv.imwrite(str(output_path), result):
        raise OSError(f'Could not write result image: {output_path}')
    return result


def save_result(scene, detection, output_path, scale=1.0):
    result = scene.copy()
    polygon = np.rint(detection.corners).astype(np.int32)
    cv.polylines(
        result, [polygon], isClosed=True, color=255, thickness=max(1, round(8 * scale))
    )
    if not cv.imwrite(str(output_path), result):
        raise OSError(f'Could not write result image: {output_path}')


def match_island(scene_path, template_path, output_path, scale=DEFAULT_SCALE):
    """Locate and save one result; use ORBDetector.detect for algorithm-only work."""
    scene = load_image(scene_path, scale)
    detector = ORBDetector(load_image(template_path, scale))
    detection = detector.detect(scene)
    save_result(scene, detection, output_path, scale)
    return detection


def main():
    parser = argparse.ArgumentParser(
        description='Rotate scenes, benchmark ORB, and save an independently validated result for every trial.'
    )
    parser.add_argument('--scene', type=Path, default=DEFAULT_SCENE)
    parser.add_argument('--template', type=Path, default=DEFAULT_TEMPLATE)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT, help='also save the last annotated trial here')
    parser.add_argument('--output-dir', type=Path, help='trial images and validation.csv (default: orb/results/<timestamp>)')
    parser.add_argument('--runs', type=int, default=100, help='number of measured detections')
    parser.add_argument('--warmup', type=int, default=3, help='untimed detections before measuring')
    parser.add_argument('--seed', type=int, default=0, help='seed for repeatable random rotations')
    parser.add_argument('--angles', type=float, nargs='+', help='explicit angles in degrees; overrides --runs')
    parser.add_argument('--live', action='store_true', help='show a continuous rotation video with ORB detection')
    parser.add_argument('--fps', type=float, default=30.0, help='live video frame rate')
    parser.add_argument('--degrees-per-second', type=float, default=30.0, help='live rotation speed')
    parser.add_argument('--duration', type=float, help='stop live playback after this many seconds')
    parser.add_argument('--frames', type=int, help='stop live playback after this many source frames')
    parser.add_argument('--headless', action='store_true', help='run live simulation without a window')
    parser.add_argument(
        '--reference-top-left', type=float, nargs=2, metavar=('X', 'Y'),
        help='verified template top-left in original scene pixels; otherwise use an untimed template match',
    )
    parser.add_argument('--min-iou', type=float, default=0.5, help='minimum overlap for a correct detection (default: 0.5)')
    parser.add_argument(
        '--scale', type=float, default=DEFAULT_SCALE,
        help=f'resize both images before measuring (default: {DEFAULT_SCALE:g})',
    )
    args = parser.parse_args()

    if args.runs < 1 or args.warmup < 0:
        parser.error('--runs must be positive and --warmup must be non-negative')
    if not np.isfinite(args.scale) or args.scale <= 0:
        parser.error('--scale must be finite and positive')
    if not np.isfinite(args.min_iou) or not 0 < args.min_iou <= 1:
        parser.error('--min-iou must be between 0 (exclusive) and 1')
    if args.angles is not None and not np.isfinite(args.angles).all():
        parser.error('--angles must contain finite numbers')
    if args.seed < 0:
        parser.error('--seed must be non-negative')

    if args.live:
        from live import main as live_main

        live_args = [
            '--detector', 'orb', '--scene', str(args.scene),
            '--template', str(args.template), '--scale', str(args.scale),
            '--fps', str(args.fps), '--degrees-per-second', str(args.degrees_per_second),
            '--min-iou', str(args.min_iou),
        ]
        for name, value in (
            ('--duration', args.duration), ('--frames', args.frames),
            ('--output-dir', args.output_dir),
        ):
            if value is not None:
                live_args.extend([name, str(value)])
        if args.reference_top_left is not None:
            live_args.extend(['--reference-top-left', *map(str, args.reference_top_left)])
        if args.headless:
            live_args.append('--headless')
        return live_main(live_args)

    try:
        return run_benchmark(args)
    except (OSError, RuntimeError, ValueError, cv.error) as error:
        parser.error(str(error))


def run_benchmark(args):
    # Establish ground truth at original resolution, independently of ORB.
    original_scene = load_image(args.scene)
    original_template = load_image(args.template)
    reference, reference_score = reference_corners(
        original_scene, original_template, args.reference_top_left
    )
    # Resize pixel-center coordinates using the same scale as the images.
    reference = (reference + 0.5) * args.scale - 0.5
    scene = resize_image(original_scene, args.scale)
    template = resize_image(original_template, args.scale)
    detector = ORBDetector(template)
    frame_count = len(args.angles) if args.angles is not None else args.runs
    frames = random_rotation_frames(scene, count=args.runs, seed=args.seed, angles=args.angles)
    output_dir = args.output_dir or SCRIPT_DIR / 'results' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / 'validation.csv'

    for _ in range(args.warmup):
        try:
            detector.detect(scene)
        except (DetectionError, cv.error):
            pass

    elapsed_times = []
    feature_times = []
    statuses = []
    with csv_path.open('w', newline='', encoding='utf-8') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=VALIDATION_FIELDS)
        writer.writeheader()
        for frame in frames:
            run, angle = frame.index, frame.angle_degrees
            # Rotation and expected geometry are prepared before starting the timer.
            rotated = frame.image
            expected = transform_corners(reference, frame.matrix)
            detection = None
            failure = None
            start = perf_counter()
            try:
                detection = detector.detect(rotated)
            except (DetectionError, cv.error) as error:
                failure = error
            elapsed = perf_counter() - start

            # Validation, drawing, disk writes and console output are all untimed.
            feature_seconds = (
                detection.feature_seconds if detection is not None
                else getattr(failure, 'feature_seconds', None)
            )
            elapsed_times.append(elapsed)
            if feature_seconds is not None:
                feature_times.append(feature_seconds)
            validation = validate_detection(detection, expected, rotated.shape, args.min_iou)
            statuses.append(validation.status)
            image_path = output_dir / f'run_{run:03d}_angle_{angle:07.3f}.png'
            error_message = str(failure) if failure is not None else validation.reason
            last_image = save_trial_result(
                rotated, detection, expected, validation, image_path,
                run, angle, elapsed, error_message,
            )
            expected_center = expected.reshape(4, 2).mean(axis=0)
            detected_corners = (
                detection.corners.reshape(4, 2)
                if detection is not None and np.isfinite(detection.corners).all() else None
            )
            detected_center = detected_corners.mean(axis=0) if detected_corners is not None else ('', '')
            writer.writerow({
                'run': run,
                'angle_degrees': float(angle),
                'status': validation.status,
                'found': validation.found,
                'elapsed_seconds': elapsed,
                'feature_seconds': feature_seconds,
                'good_matches': getattr(detection or failure, 'good_matches', 0),
                'inliers': getattr(detection or failure, 'inliers', 0),
                'expected_center_x': float(expected_center[0]),
                'expected_center_y': float(expected_center[1]),
                'detected_center_x': detected_center[0],
                'detected_center_y': detected_center[1],
                'center_error_pixels': validation.center_error_pixels,
                'max_corner_error_pixels': validation.max_corner_error_pixels,
                'polygon_iou': validation.iou,
                'reference_score': reference_score,
                'expected_corners': json.dumps(expected.reshape(4, 2).tolist()),
                'detected_corners': json.dumps(detected_corners.tolist()) if detected_corners is not None else '',
                'output_image': image_path.name,
                'error': error_message,
            })
            csv_file.flush()
            center_error = (
                f'{validation.center_error_pixels:.2f}px'
                if validation.center_error_pixels is not None else 'n/a'
            )
            print(
                f'{run:03d}/{frame_count} angle={angle:7.3f} deg '
                f'{validation.status}: IoU={validation.iou:.3f}, '
                f'center error={center_error}, detection={elapsed * 1000:.3f} ms '
                f'-> {image_path.name}'
            )

    if not cv.imwrite(str(args.output), last_image):
        raise OSError(f'Could not write result image: {args.output}')
    print(
        f'Scene: {scene.shape[1]} x {scene.shape[0]}; '
        f'template: {template.shape[1]} x {template.shape[0]}; '
        f'scale: {args.scale:g}; runs: {frame_count}; warmup: {args.warmup}'
    )
    print(
        f'ORB settings: patchSize={detector.orb.getPatchSize()}, '
        f'edgeThreshold={detector.orb.getEdgeThreshold()}'
    )
    for label, times in (
        ('ORB features (detectAndCompute)', feature_times),
        ('Full detection (features + matching + RANSAC)', elapsed_times),
    ):
        if times:
            print(
                f'{label}: mean {statistics.mean(times):.6f} s '
                f'({statistics.mean(times) * 1000:.3f} ms), '
                f'median {statistics.median(times) * 1000:.3f} ms'
            )
    passed = statuses.count('PASS')
    print(f'Validated: {passed}/{frame_count} ({100 * passed / frame_count:.1f}%)')
    print(' | '.join(f'{status}: {statuses.count(status)}' for status in dict.fromkeys(statuses)))
    print(f'All trials found target: {"YES" if passed == frame_count else "NO"}')
    print(f'Reference score: {reference_score:.6f}' if reference_score is not None else 'Reference: supplied coordinates')
    print(f'Images and CSV: {output_dir}')
    print(f'Last trial: {args.output}')
    return 0 if passed == frame_count else 1

if __name__ == '__main__':
    raise SystemExit(main())
