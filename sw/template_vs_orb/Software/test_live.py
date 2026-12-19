from argparse import Namespace
from contextlib import redirect_stdout
import csv
import io
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2 as cv
import numpy as np

import live
from simulation import RotationVideo, transform_corners


REFERENCE = np.float32([[70, 40], [110, 40], [110, 70], [70, 70]]).reshape(4, 1, 2)


def await_count(worker, count):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        result = worker.latest_result()
        if worker.processed_count >= count:
            return result
        time.sleep(0.005)
    raise AssertionError(f'Worker processed {worker.processed_count} frames, expected {count}')


class WorkerTests(unittest.TestCase):
    def test_both_detectors_get_same_frame_and_failures_still_record(self):
        source = np.full((120, 240), 80, np.uint8)
        video = RotationVideo(source)
        frames = [video.frame_at(0), video.frame_at(0.1)]
        mapped = {id(frame.image): frame for frame in frames}
        received = {'ORB': [], 'Template': []}

        class Detector:
            def __init__(self, name):
                self.name = name

            def detect(self, image):
                frame = mapped[id(image)]
                received[self.name].append(frame.index)
                if self.name == 'Template' and len(received[self.name]) == 1:
                    raise RuntimeError('intentional detection failure')
                return SimpleNamespace(corners=transform_corners(REFERENCE, frame.matrix))

        with tempfile.TemporaryDirectory(prefix='live_recording_') as directory:
            worker = live.DetectionWorker(
                {name: Detector(name) for name in received}, REFERENCE, output_dir=directory
            )
            try:
                worker.submit(frames[0])
                first = await_count(worker, 1)
                self.assertEqual([item.validation.status for item in first.results], ['PASS', 'NOT_FOUND'])
                worker.submit(frames[1])
                second = await_count(worker, 2)
                self.assertTrue(all(item.validation.found for item in second.results))
            finally:
                worker.close()
            self.assertEqual(received['ORB'], received['Template'])
            with (Path(directory) / 'live_validation.csv').open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 4)
            self.assertIn('intentional detection failure', rows[1]['error'])
            self.assertEqual(rows[0]['frame'], rows[1]['frame'])
            self.assertEqual(rows[2]['frame'], rows[3]['frame'])
            for row in rows:
                image = cv.imread(str(Path(directory) / row['output_image']))
                self.assertEqual(image.shape[:2], source.shape)
                self.assertGreaterEqual(float(row['elapsed_seconds']), 0)

    def test_pending_frames_are_replaced_instead_of_blocking_the_source(self):
        entered = threading.Event()
        release = threading.Event()
        frames = list(RotationVideo(np.zeros((120, 240), np.uint8)).frames(4))
        mapped = {id(frame.image): frame for frame in frames}
        received = []

        class SlowDetector:
            def detect(self, image):
                frame = mapped[id(image)]
                received.append(frame.index)
                if frame.index == 1:
                    entered.set()
                    if not release.wait(3):
                        raise RuntimeError('test release timed out')
                return SimpleNamespace(corners=transform_corners(REFERENCE, frame.matrix))

        worker = live.DetectionWorker({'ORB': SlowDetector()}, REFERENCE)
        try:
            worker.submit(frames[0])
            self.assertTrue(entered.wait(3))
            for frame in frames[1:]:
                worker.submit(frame)
            release.set()
        finally:
            release.set()
            worker.close()
        self.assertEqual(received, [1, 4])
        self.assertEqual(worker.latest_result().frame.index, 4)

    def test_validation_and_recording_are_outside_detection_timing(self):
        timing = {'active': False, 'calls': 0}
        frame = RotationVideo(np.zeros((120, 240), np.uint8)).frame_at(0)
        actual_validate = live.validate_detection
        actual_write = cv.imwrite

        class Detector:
            def detect(self, image):
                self_test.assertTrue(timing['active'])
                return SimpleNamespace(corners=REFERENCE.copy())

        def clock():
            timing['active'] = not timing['active']
            timing['calls'] += 1
            return float(timing['calls'])

        def validate(*args, **kwargs):
            self.assertFalse(timing['active'])
            return actual_validate(*args, **kwargs)

        def write(*args, **kwargs):
            self.assertFalse(timing['active'])
            return actual_write(*args, **kwargs)

        self_test = self
        with tempfile.TemporaryDirectory(prefix='live_timing_') as directory:
            with patch.object(live.time, 'perf_counter', clock), \
                 patch.object(live, 'validate_detection', validate), \
                 patch.object(cv, 'imwrite', write):
                worker = live.DetectionWorker({'ORB': Detector()}, REFERENCE, output_dir=directory)
                worker.submit(frame)
                worker.close()
        self.assertEqual(timing['calls'], 2)
        self.assertFalse(timing['active'])


class IndependentWorkerTests(unittest.TestCase):
    def test_orb_keeps_processing_while_template_matching_is_blocked(self):
        entered = threading.Event()
        release = threading.Event()
        frames = list(RotationVideo(np.zeros((120, 240), np.uint8)).frames(3))
        mapped = {id(frame.image): frame for frame in frames}
        received = {'ORB': [], 'Template': []}

        class Detector:
            def __init__(self, name):
                self.name = name

            def detect(self, image):
                frame = mapped[id(image)]
                received[self.name].append(frame.index)
                if self.name == 'Template' and frame.index == 1:
                    entered.set()
                    if not release.wait(3):
                        raise RuntimeError('test release timed out')
                return SimpleNamespace(corners=transform_corners(REFERENCE, frame.matrix))

        pool = live.IndependentDetectors(
            {name: Detector(name) for name in received}, REFERENCE
        )
        try:
            pool.submit(frames[0])
            self.assertTrue(entered.wait(3))
            await_count(pool.workers['ORB'], 1)
            for count, frame in enumerate(frames[1:], start=2):
                pool.submit(frame)
                await_count(pool.workers['ORB'], count)
            latest = pool.latest_results()
            self.assertEqual(latest['ORB'].frame.index, 3)
            self.assertIsNone(latest['Template'])
            self.assertEqual(received['ORB'], [1, 2, 3])
            self.assertEqual(received['Template'], [1])
        finally:
            release.set()
            latest = pool.close()
        self.assertEqual(received['Template'], [1, 3])
        self.assertEqual(latest['Template'].frame.index, 3)
        self.assertTrue(all(not worker._thread.is_alive() for worker in pool.workers.values()))

    def test_concurrent_results_are_all_recorded_and_failure_does_not_stop_either_worker(self):
        frames = list(RotationVideo(np.zeros((120, 240), np.uint8)).frames(4))
        mapped = {id(frame.image): frame for frame in frames}

        class Detector:
            def __init__(self, name):
                self.name = name

            def detect(self, image):
                frame = mapped[id(image)]
                if self.name == 'Template' and frame.index == 2:
                    raise RuntimeError('independent missing match')
                return SimpleNamespace(corners=transform_corners(REFERENCE, frame.matrix))

        with tempfile.TemporaryDirectory(prefix='live_independent_') as directory:
            pool = live.IndependentDetectors(
                {name: Detector(name) for name in ('ORB', 'Template')},
                REFERENCE, output_dir=directory,
            )
            try:
                for count, frame in enumerate(frames, start=1):
                    pool.submit(frame)
                    for worker in pool.workers.values():
                        await_count(worker, count)
            finally:
                pool.close()
            with (Path(directory) / 'live_validation.csv').open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 8)
            self.assertEqual(len({(row['detector'], row['frame']) for row in rows}), 8)
            failed = [row for row in rows if row['status'] == 'NOT_FOUND']
            self.assertEqual(len(failed), 1)
            self.assertEqual((failed[0]['detector'], failed[0]['frame']), ('Template', '2'))
            self.assertIn('independent missing match', failed[0]['error'])
            for row in rows:
                self.assertIsNotNone(cv.imread(str(Path(directory) / row['output_image'])))
            self.assertTrue(all(worker.processed_count == 4 for worker in pool.workers.values()))


class DisplayTests(unittest.TestCase):
    def test_processed_panel_keeps_its_own_image_and_frame_age(self):
        old = RotationVideo(np.full((120, 240), 50, np.uint8)).frame_at(0)
        current = RotationVideo(np.full((120, 240), 200, np.uint8)).frame_at(1)
        expected = transform_corners(REFERENCE, old.matrix)
        detection = SimpleNamespace(corners=expected)
        validation = live.validate_detection(detection, expected, old.image.shape)
        result = live.DetectorResult('ORB', detection, validation, 0.005)
        batch = live.ProcessedFrame(old, expected, (result,))
        text = []
        actual_text = cv.putText

        def record_text(image, message, *args, **kwargs):
            text.append(message)
            return actual_text(image, message, *args, **kwargs)

        with patch.object(cv, 'putText', record_text):
            output = live.compose_view(current, batch, ['ORB'], display_width=600)
        self.assertTrue(any('Frame 1' in message and 'age 1.00s' in message for message in text))
        self.assertIn('detect 5.00 ms | IoU 1.000 | center 0.00 px', text)
        self.assertIn('Source 30.0 FPS', text)
        np.testing.assert_array_equal(output[180, 150], [200, 200, 200])
        np.testing.assert_array_equal(output[180, 450], [50, 50, 50])
        np.testing.assert_array_equal(old.image, np.full((120, 240), 50, np.uint8))

    def test_independent_panels_show_their_own_frames_and_ages(self):
        current = RotationVideo(np.full((120, 240), 200, np.uint8)).frame_at(1)
        orb_frame = RotationVideo(np.full((120, 240), 50, np.uint8)).frame_at(0.3)
        template_frame = RotationVideo(np.full((120, 240), 90, np.uint8)).frame_at(0)
        batches = {}
        for name, frame in [('ORB', orb_frame), ('Template', template_frame)]:
            expected = transform_corners(REFERENCE, frame.matrix)
            detection = SimpleNamespace(corners=expected)
            validation = live.validate_detection(detection, expected, frame.image.shape)
            result = live.DetectorResult(name, detection, validation, 0.005)
            batches[name] = live.ProcessedFrame(frame, expected, (result,))
        text = []
        actual_text = cv.putText

        def record_text(image, message, *args, **kwargs):
            text.append(message)
            return actual_text(image, message, *args, **kwargs)

        with patch.object(cv, 'putText', record_text):
            output = live.compose_view(current, batches, ['ORB', 'Template'], display_width=900)
        self.assertTrue(any('Frame 10' in message and 'age 0.70s' in message for message in text))
        self.assertTrue(any('Frame 1 |' in message and 'age 1.00s' in message for message in text))
        for x, value in [(150, 200), (450, 50), (750, 90)]:
            np.testing.assert_array_equal(output[180, x], [value, value, value])

    def test_gui_keeps_showing_source_frames_while_detection_is_slow(self):
        in_detection = threading.Event()
        shown_while_busy = []

        class SlowDetector:
            def detect(self, image):
                in_detection.set()
                time.sleep(0.15)
                in_detection.clear()
                return SimpleNamespace(corners=REFERENCE.copy())

        args = Namespace(
            fps=120, degrees_per_second=30, start_angle=0, min_iou=0.5,
            output_dir=None, duration=None, frames=5, headless=False, display_width=600,
        )

        def show(*args):
            if in_detection.is_set():
                shown_while_busy.append(True)

        with patch.object(cv, 'namedWindow'), patch.object(cv, 'resizeWindow'), \
             patch.object(cv, 'destroyWindow'), patch.object(cv, 'imshow', side_effect=show), \
             patch.object(cv, 'waitKey', return_value=-1), \
             patch.object(cv, 'getWindowProperty', return_value=1), redirect_stdout(io.StringIO()):
            code = live.run_live(args, np.zeros((120, 240), np.uint8), REFERENCE, {'ORB': SlowDetector()})
        self.assertEqual(code, 0)
        self.assertGreaterEqual(len(shown_while_busy), 3)

    def test_finite_headless_run_writes_a_final_preview_and_independent_records(self):
        class Detector:
            def detect(self, image):
                return SimpleNamespace(corners=REFERENCE.copy())

        with tempfile.TemporaryDirectory(prefix='live_headless_') as directory:
            args = Namespace(
                fps=120, degrees_per_second=30, start_angle=0, min_iou=0.5,
                output_dir=Path(directory), duration=None, frames=4, headless=True,
                display_width=600,
            )
            with patch.object(cv, 'namedWindow', side_effect=AssertionError('Headless opened GUI')), \
                 redirect_stdout(io.StringIO()):
                code = live.run_live(
                    args, np.zeros((120, 240), np.uint8), REFERENCE,
                    {'ORB': Detector(), 'Template': Detector()},
                )
            self.assertEqual(code, 0)
            self.assertIsNotNone(cv.imread(str(Path(directory) / 'preview.png')))
            with (Path(directory) / 'live_validation.csv').open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertGreaterEqual(len(rows), 2)
            self.assertEqual({row['detector'] for row in rows}, {'ORB', 'Template'})
            for name in ('ORB', 'Template'):
                indices = [int(row['frame']) for row in rows if row['detector'] == name]
                self.assertEqual(indices, sorted(set(indices)))
                self.assertEqual(indices[-1], 4)

    def test_headless_without_a_finite_limit_is_rejected_before_loading(self):
        with patch.object(live, 'prepare_detectors', side_effect=AssertionError('Loaded before validation')), \
             patch.object(live, 'run_live', side_effect=AssertionError('Ran without limit')), \
             redirect_stdout(io.StringIO()), patch('sys.stderr', io.StringIO()):
            with self.assertRaises(SystemExit) as error:
                live.main(['--headless'])
        self.assertEqual(error.exception.code, 2)


if __name__ == '__main__':
    unittest.main()
