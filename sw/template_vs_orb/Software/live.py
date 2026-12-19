"""Live rotation simulation shared by ORB and template matching.

The source follows wall time. Each detector independently processes its latest
available frame. Panels retain the actual source image and frame number, so a
slow detector never blocks another or paints an old result on newer input.
"""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
import threading
import time

import cv2 as cv
import numpy as np

from simulation import RotationVideo, transform_corners
from orb.main import (
    DEFAULT_SCALE, ORBDetector, load_image, reference_corners, resize_image,
    validate_detection,
)
from templateMatching.main import DEFAULT_METHOD, SUPPORTED_METHODS, TemplateMatcher


PROJECT_DIR = Path(__file__).resolve().parent
WINDOW_NAME = 'Camera attitude - live comparison'
RECORD_FIELDS = [
    'frame', 'timestamp_seconds', 'angle_degrees', 'detector', 'status', 'found',
    'elapsed_seconds', 'polygon_iou', 'center_error_pixels',
    'max_corner_error_pixels', 'output_image', 'error',
]


@dataclass(frozen=True)
class DetectorResult:
    name: str
    detection: object
    validation: object
    elapsed_seconds: float
    error: str = ''


@dataclass(frozen=True)
class ProcessedFrame:
    frame: object
    expected_corners: np.ndarray
    results: tuple


def _text(image, text, position, color=(235, 235, 235), scale=0.45):
    cv.putText(image, text, position, cv.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3)
    cv.putText(image, text, position, cv.FONT_HERSHEY_SIMPLEX, scale, color, 1)


def annotate_result(batch, result):
    """Draw only on the exact image from which this result was calculated."""
    image = cv.cvtColor(batch.frame.image, cv.COLOR_GRAY2BGR)
    expected = np.rint(batch.expected_corners).astype(np.int32)
    cv.polylines(image, [expected], True, (0, 210, 0), 2)
    center = tuple(int(value) for value in np.rint(expected.reshape(4, 2).mean(axis=0)))
    cv.drawMarker(image, center, (0, 210, 0), cv.MARKER_CROSS, 9, 1)
    if result.detection is not None:
        corners = np.asarray(result.detection.corners)
        if np.isfinite(corners).all():
            limit = 4 * max(image.shape[:2])
            polygon = np.rint(np.clip(corners, -limit, limit)).astype(np.int32)
            cv.polylines(image, [polygon], True, (0, 180, 255), 1)
    color = (0, 230, 0) if result.validation.found else (70, 70, 255)
    _text(image, f'{result.name}: {result.validation.status}', (8, 20), color)
    _text(image, f'IoU {result.validation.iou:.3f} | detect {result.elapsed_seconds * 1000:.2f} ms', (8, 39), color)
    return image


class ResultRecorder:
    """Share one CSV safely; image writing never holds the CSV lock."""

    def __init__(self, output_dir):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._file = (self.output_dir / 'live_validation.csv').open(
            'w', newline='', encoding='utf-8'
        )
        self._writer = csv.DictWriter(self._file, fieldnames=RECORD_FIELDS)
        self._writer.writeheader()

    def record(self, batch):
        for result in batch.results:
            filename = f'frame_{batch.frame.index:06d}_{result.name.lower()}.png'
            if not cv.imwrite(str(self.output_dir / filename), annotate_result(batch, result)):
                raise OSError(f'Could not save {filename}')
            row = {
                'frame': batch.frame.index,
                'timestamp_seconds': batch.frame.timestamp_seconds,
                'angle_degrees': batch.frame.angle_degrees,
                'detector': result.name,
                'status': result.validation.status,
                'found': result.validation.found,
                'elapsed_seconds': result.elapsed_seconds,
                'polygon_iou': result.validation.iou,
                'center_error_pixels': result.validation.center_error_pixels,
                'max_corner_error_pixels': result.validation.max_corner_error_pixels,
                'output_image': filename,
                'error': result.error,
            }
            with self._lock:
                self._writer.writerow(row)
                self._file.flush()

    def close(self):
        with self._lock:
            self._file.close()


class DetectionWorker:
    """Process a detector's newest pending frame, without an accumulating queue."""

    def __init__(self, detectors, reference, min_iou=0.5, output_dir=None, recorder=None):
        if not detectors:
            raise ValueError('At least one detector is required.')
        self.detectors = dict(detectors)
        self.reference = np.asarray(reference, dtype=np.float32).copy()
        self.min_iou = min_iou
        self.output_dir = Path(output_dir) if output_dir is not None else None
        self._condition = threading.Condition()
        self._pending = None
        self._latest = None
        self._stopping = False
        self._error = None
        self.processed_count = 0
        self.outcomes = {}
        self._owns_recorder = recorder is None and self.output_dir is not None
        self._recorder = ResultRecorder(self.output_dir) if self._owns_recorder else recorder
        self._thread = threading.Thread(
            target=self._serve, name='live-' + '-'.join(self.detectors), daemon=True
        )
        self._thread.start()

    def submit(self, frame):
        with self._condition:
            if self._stopping:
                raise RuntimeError('The detector worker is already stopping.')
            self._pending = frame
            self._condition.notify()

    def latest_result(self):
        with self._condition:
            if self._error is not None:
                raise RuntimeError(f'Live detector worker failed: {self._error}') from self._error
            return self._latest

    def _process(self, frame):
        expected = transform_corners(self.reference, frame.matrix)
        results = []
        for name, detector in self.detectors.items():
            detection = None
            failure = ''
            start = time.perf_counter()
            try:
                detection = detector.detect(frame.image)
            except (RuntimeError, ValueError, cv.error) as error:
                failure = str(error)
            elapsed = time.perf_counter() - start
            validation = validate_detection(detection, expected, frame.image.shape, self.min_iou)
            results.append(DetectorResult(name, detection, validation, elapsed, failure or validation.reason))
        return ProcessedFrame(frame, expected, tuple(results))

    def _record(self, batch):
        for result in batch.results:
            counts = self.outcomes.setdefault(result.name, {})
            status = result.validation.status
            counts[status] = counts.get(status, 0) + 1
        if self._recorder is not None:
            self._recorder.record(batch)

    def _serve(self):
        try:
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._pending is not None or self._stopping)
                    if self._pending is None:
                        return
                    frame = self._pending
                    self._pending = None
                batch = self._process(frame)
                self._record(batch)
                with self._condition:
                    self.processed_count += 1
                    self._latest = batch
        except Exception as error:
            with self._condition:
                self._error = error
        finally:
            if self._owns_recorder:
                self._recorder.close()

    def request_stop(self):
        with self._condition:
            self._stopping = True
            self._condition.notify()

    def close(self, timeout=30):
        """Finish the current and final pending frame, then release recording files."""
        self.request_stop()
        self._thread.join(timeout)
        if self._thread.is_alive():
            raise RuntimeError('The detector worker did not finish during shutdown.')
        return self.latest_result()


class IndependentDetectors:
    """Broadcast shared input to one independently paced worker per detector."""

    def __init__(self, detectors, reference, min_iou=0.5, output_dir=None):
        if not detectors:
            raise ValueError('At least one detector is required.')
        self._recorder = ResultRecorder(output_dir) if output_dir is not None else None
        self.workers = {}
        try:
            for name, detector in detectors.items():
                self.workers[name] = DetectionWorker(
                    {name: detector}, reference, min_iou, recorder=self._recorder
                )
        except Exception:
            self.close()
            raise

    def submit(self, frame):
        for worker in self.workers.values():
            worker.submit(frame)

    def latest_results(self):
        return {name: worker.latest_result() for name, worker in self.workers.items()}

    def close(self):
        # Stop every worker before joining any, and close all even if one failed.
        for worker in self.workers.values():
            worker.request_stop()
        results = {}
        errors = []
        try:
            for name, worker in self.workers.items():
                try:
                    results[name] = worker.close()
                except RuntimeError as error:
                    errors.append(error)
        finally:
            if self._recorder is not None:
                self._recorder.close()
        if errors:
            raise errors[0]
        return results


def compose_view(frame, batch, detector_names, display_width=1500, paused=False):
    """Render source plus matching processed-frame panels without changing inputs."""
    names = list(detector_names)
    panel_width = max(160, int(display_width) // (len(names) + 1))
    panel_height = max(1, round(frame.image.shape[0] * panel_width / frame.image.shape[1]))
    header = 82
    footer = 32
    canvas = np.full((header + panel_height + footer, panel_width * (len(names) + 1), 3), 24, np.uint8)
    source = cv.cvtColor(frame.image, cv.COLOR_GRAY2BGR)
    source_rate = (
        f'Source {(frame.index - 1) / frame.timestamp_seconds:.1f} FPS'
        if frame.timestamp_seconds > 0 and frame.index > 1 else 'Source playback starting'
    )
    panels = [('LIVE SOURCE' + (' - PAUSED' if paused else ''), source,
               f'Frame {frame.index} | {frame.angle_degrees:.2f} deg | t={frame.timestamp_seconds:.2f}s',
               source_rate)]
    # Also accept a single processed frame for callers rendering a stored result.
    batches = (
        {result.name: batch for result in batch.results}
        if isinstance(batch, ProcessedFrame) else (batch or {})
    )
    for name in names:
        processed = batches.get(name)
        result = next((item for item in processed.results if item.name == name), None) if processed else None
        if result is None:
            panels.append((name + ' - waiting', np.zeros_like(source), 'Preparing first result...', ''))
        else:
            age = max(0.0, frame.timestamp_seconds - processed.frame.timestamp_seconds)
            center_error = (
                f'{result.validation.center_error_pixels:.2f} px'
                if result.validation.center_error_pixels is not None else 'n/a'
            )
            metrics = (
                f'detect {result.elapsed_seconds * 1000:.2f} ms | '
                f'IoU {result.validation.iou:.3f} | center {center_error}'
            )
            panels.append((f'{name} - {result.validation.status}', annotate_result(processed, result),
                           f'Frame {processed.frame.index} | {processed.frame.angle_degrees:.2f} deg | age {age:.2f}s',
                           metrics))
    for index, (title, picture, details, metrics) in enumerate(panels):
        x = index * panel_width
        cv.putText(canvas, title, (x + 8, 22), cv.FONT_HERSHEY_SIMPLEX, 0.46, (240, 240, 240), 1)
        cv.putText(canvas, details, (x + 8, 44), cv.FONT_HERSHEY_SIMPLEX, 0.37, (185, 185, 185), 1)
        cv.putText(canvas, metrics, (x + 8, 65), cv.FONT_HERSHEY_SIMPLEX, 0.4, (220, 220, 220), 1)
        canvas[header:header + panel_height, x:x + panel_width] = cv.resize(
            picture, (panel_width, panel_height), interpolation=cv.INTER_AREA
        )
    cv.putText(canvas, 'SPACE: pause/resume | Q / ESC: quit | green: expected | orange: detected | older result frames retain their own image',
               (8, header + panel_height + 20), cv.FONT_HERSHEY_SIMPLEX, 0.4, (220, 220, 220), 1)
    return canvas


def prepare_detectors(args):
    original_scene = load_image(args.scene)
    original_template = load_image(args.template)
    reference, score = reference_corners(original_scene, original_template, args.reference_top_left)
    scene = resize_image(original_scene, args.scale)
    template = resize_image(original_template, args.scale)
    detectors = {}
    if args.detector in ('both', 'orb'):
        detectors['ORB'] = ORBDetector(template)
    if args.detector in ('both', 'template'):
        center = tuple(float(value) for value in reference.reshape(4, 2).mean(axis=0))
        height, width = original_template.shape[:2]
        detectors['Template'] = TemplateMatcher.from_scene(
            original_scene, center, crop_size=(width, height), scale=args.scale,
            method_name=args.method,
        )
    reference = (reference + 0.5) * args.scale - 0.5
    return scene, reference, score, detectors


def run_live(args, scene, reference, detectors):
    video = RotationVideo(scene, args.fps, args.degrees_per_second, args.start_angle)
    workers = IndependentDetectors(detectors, reference, args.min_iou, args.output_dir)
    started = time.monotonic()
    paused_at = None
    paused_seconds = 0.0
    next_frame_at = 0.0
    generated = 0
    frame = None
    previous_view_key = None
    window_created = False
    try:
        if not args.headless:
            cv.namedWindow(WINDOW_NAME, cv.WINDOW_NORMAL)
            window_created = True
        while True:
            now = time.monotonic()
            elapsed = (paused_at if paused_at is not None else now) - started - paused_seconds
            if args.duration is not None and elapsed >= args.duration:
                break
            if paused_at is None and elapsed >= next_frame_at:
                frame = video.frame_at(elapsed, index=generated + 1)
                generated += 1
                workers.submit(frame)
                next_frame_at = elapsed + 1 / args.fps
            batches = workers.latest_results()
            if frame is not None and not args.headless:
                view_key = (
                    frame.index,
                    tuple((name, batch.frame.index if batch else None) for name, batch in batches.items()),
                    paused_at is not None,
                )
                if view_key != previous_view_key:
                    view = compose_view(frame, batches, detectors, args.display_width, paused_at is not None)
                    cv.imshow(WINDOW_NAME, view)
                    if previous_view_key is None:
                        cv.resizeWindow(WINDOW_NAME, view.shape[1], view.shape[0])
                    previous_view_key = view_key
                key = cv.waitKey(1) & 0xFF
                if key in (27, ord('q'), ord('Q')):
                    break
                if key == ord(' '):
                    if paused_at is None:
                        paused_at = time.monotonic()
                    else:
                        paused_seconds += time.monotonic() - paused_at
                        paused_at = None
                try:
                    if cv.getWindowProperty(WINDOW_NAME, cv.WND_PROP_VISIBLE) < 1:
                        break
                except cv.error:
                    break
            if args.frames is not None and generated >= args.frames:
                break
            time.sleep(min(0.01, max(0.001, next_frame_at - elapsed)))
    finally:
        if window_created:
            try:
                cv.destroyWindow(WINDOW_NAME)
            except cv.error:
                pass  # The user may already have closed the native window.
        batches = workers.close()
    if args.output_dir is not None and frame is not None:
        preview = compose_view(frame, batches, detectors, args.display_width)
        if not cv.imwrite(str(Path(args.output_dir) / 'preview.png'), preview):
            raise OSError('Could not save the final live preview.')
    print(f'Live source frames: {generated}')
    for name, worker in workers.workers.items():
        counts = worker.outcomes.get(name, {})
        print(f'{name}: processed={worker.processed_count}; ' + ', '.join(f'{status}={count}' for status, count in counts.items()))
    if args.output_dir is not None:
        print(f'Recorded images and CSV: {args.output_dir}')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='Live rotating video with shared ORB/template matching input.')
    parser.add_argument('--detector', choices=('both', 'orb', 'template'), default='both')
    parser.add_argument('--scene', type=Path, default=PROJECT_DIR / 'orb' / 'denmark.png')
    parser.add_argument('--template', type=Path, default=PROJECT_DIR / 'orb' / 'egeholm.png')
    parser.add_argument('--scale', type=float, default=DEFAULT_SCALE)
    parser.add_argument('--fps', type=float, default=30)
    parser.add_argument('--degrees-per-second', type=float, default=30)
    parser.add_argument('--start-angle', type=float, default=0)
    parser.add_argument('--duration', type=float, help='stop after this many seconds of playback')
    parser.add_argument('--frames', type=int, help='stop after generating this many source frames')
    parser.add_argument('--headless', action='store_true', help='process without opening a window; requires duration or frames')
    parser.add_argument('--output-dir', type=Path, help='record each processed frame and its validation')
    parser.add_argument(
        '--method', choices=SUPPORTED_METHODS, default=DEFAULT_METHOD,
        help=f'single template matching method (default: {DEFAULT_METHOD})',
    )
    parser.add_argument('--reference-top-left', type=float, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('--min-iou', type=float, default=0.5)
    parser.add_argument('--display-width', type=int, default=1500)
    args = parser.parse_args(argv)
    for label, value in (('--scale', args.scale), ('--fps', args.fps)):
        if not np.isfinite(value) or value <= 0:
            parser.error(f'{label} must be finite and positive')
    if not np.isfinite([args.degrees_per_second, args.start_angle]).all():
        parser.error('rotation speed and starting angle must be finite')
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error('--duration must be finite and positive')
    if args.frames is not None and args.frames < 1:
        parser.error('--frames must be positive')
    if args.headless and args.duration is None and args.frames is None:
        parser.error('--headless requires --duration or --frames')
    if not np.isfinite(args.min_iou) or not 0 < args.min_iou <= 1:
        parser.error('--min-iou must be between 0 (exclusive) and 1')
    if args.display_width < 480:
        parser.error('--display-width must be at least 480')
    try:
        scene, reference, score, detectors = prepare_detectors(args)
        print(f'Live simulation: {args.fps:g} FPS, {args.degrees_per_second:g} deg/s, scale {args.scale:g}')
        if 'Template' in detectors:
            print(f'Template matching method: {args.method}')
        print(f'Reference match: {score:.6f}' if score is not None else 'Reference: supplied coordinates')
        if not args.headless:
            print('SPACE pauses/resumes; Q or ESC closes the live view.')
        return run_live(args, scene, reference, detectors)
    except (OSError, RuntimeError, ValueError, cv.error) as error:
        parser.error(str(error))


if __name__ == '__main__':
    raise SystemExit(main())
