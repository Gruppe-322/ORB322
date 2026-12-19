import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import blur_program


class GenerateTestMatrixTests(unittest.TestCase):
    def test_generates_each_tilt_and_evenly_spaced_roll(self):
        coverage = {
            "minimum_covered_fraction": 0.9,
            "minimum_fully_covered_fraction": 0.8,
        }
        with patch.object(
            blur_program, "generate_test_set", return_value=coverage
        ) as generate_test_set:
            result = blur_program.generate_test_matrix(
                output_dir=Path("output"),
                mosaic_key="full_1810",
                start_tilts_deg=[10.0, 20.0],
                azimuth_deg=90.0,
                angle_per_increment_deg=0.0035,
                increments=3,
                roll_slices=4,
            )

        calls = [call.kwargs for call in generate_test_set.call_args_list]
        self.assertEqual(len(calls), 8)
        self.assertEqual(
            [call["roll_deg"] for call in calls],
            [0.0, 90.0, 180.0, 270.0] * 2,
        )
        self.assertEqual(
            [call["start_tilt_deg"] for call in calls],
            [10.0] * 4 + [20.0] * 4,
        )
        self.assertEqual([call["roll_slice_index"] for call in calls[:4]], [0, 1, 2, 3])
        self.assertEqual(
            result,
            {
                "minimum_covered_fraction": 0.9,
                "minimum_fully_covered_fraction": 0.8,
            },
        )

    def test_rejects_duplicate_tilts_before_rendering(self):
        with patch.object(blur_program, "generate_test_set") as generate_test_set:
            with self.assertRaisesRegex(ValueError, "unique"):
                blur_program.generate_test_matrix(
                    output_dir=Path("output"),
                    mosaic_key="full_1810",
                    start_tilts_deg=[10.0, 10.0],
                    azimuth_deg=0.0,
                    angle_per_increment_deg=0.0035,
                    increments=1,
                    roll_slices=1,
                )
        generate_test_set.assert_not_called()

    def test_rejects_out_of_range_start_tilt_before_rendering(self):
        with patch.object(blur_program, "generate_test_set") as generate_test_set:
            with self.assertRaisesRegex(ValueError, "start tilt"):
                blur_program.generate_test_matrix(
                    output_dir=Path("output"),
                    mosaic_key="full_1810",
                    start_tilts_deg=[80.0],
                    azimuth_deg=0.0,
                    angle_per_increment_deg=0.0035,
                    increments=1,
                    roll_slices=1,
                )
        generate_test_set.assert_not_called()

    def test_single_series_keeps_roll_and_start_tilt_in_metadata(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source_mosaic = root / "mosaic.tif"
            source_mosaic.write_bytes(b"test")
            output_dir = root / "output"
            base_camera = {
                "sensor_width_px": 4,
                "sensor_height_px": 3,
                "altitude_m": 550000.0,
                "subpoint_latitude_deg": 57.0,
                "subpoint_longitude_deg": 9.0,
                "roll_deg": 90.0,
                "camera_right_ecef": np.array([1.0, 0.0, 0.0]),
                "camera_up_ecef": np.array([0.0, 1.0, 0.0]),
                "camera_forward_ecef": np.array([0.0, 0.0, -1.0]),
                "actual_off_nadir_deg": 10.0,
                "actual_look_azimuth_deg": 90.0,
                "pixel_pitch_um": 1.55,
                "focal_length_mm": 25.0,
                "principal_x_px": 1.5,
                "principal_y_px": 1.0,
                "focal_length_px": 10.0,
            }

            def render_reference(_source, png_path, _tiff_path, _json_path, *_args, **_kwargs):
                image = np.full((3, 4, 4), 255, dtype=np.uint8)
                self.assertTrue(cv2.imwrite(str(png_path), image))
                return {"reference": True}

            def rotate_camera(camera, rotation_deg):
                result = dict(camera)
                result["actual_off_nadir_deg"] += rotation_deg
                return result

            with (
                patch.object(blur_program, "MOSAICS", {"test": source_mosaic}),
                patch.object(
                    blur_program, "build_camera_from_config", return_value=base_camera
                ) as build_camera,
                patch.object(
                    blur_program,
                    "camera_for_sensor_vertical_offset",
                    side_effect=rotate_camera,
                ),
                patch.object(
                    blur_program, "expanded_reference_bounds", return_value=(0, 0, 0, 0)
                ),
                patch.object(blur_program, "render_camera", side_effect=render_reference),
                patch.object(blur_program, "pose_homography", return_value=np.eye(3)),
            ):
                blur_program.generate_test_set(
                    output_dir=output_dir,
                    mosaic_key="test",
                    start_tilt_deg=10.0,
                    azimuth_deg=90.0,
                    angle_per_increment_deg=0.0035,
                    increments=1,
                    roll_deg=90.0,
                    roll_slice_index=1,
                    roll_slice_count=4,
                )

            self.assertEqual(build_camera.call_args.kwargs["roll_deg"], 90.0)
            metadata_path = next(output_dir.glob("sim_metadata_*_blur_step_01.json"))
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            self.assertEqual(metadata["motion_blur"]["start_off_nadir_deg"], 10.0)
            self.assertEqual(metadata["motion_blur"]["end_off_nadir_deg"], 10.0035)
            self.assertEqual(metadata["motion_blur"]["roll_deg"], 90.0)
            self.assertEqual(metadata["motion_blur"]["roll_slice_index"], 1)
            self.assertEqual(metadata["motion_blur"]["roll_slice_count"], 4)
            self.assertEqual(metadata["motion_blur"]["motion_axis"], "sensor_vertical")

    def test_blur_translation_stays_vertical_for_each_roll(self):
        for azimuth in (0.0, 90.0):
            for roll in (0.0, 72.0, 180.0, 270.0):
                base_camera = blur_program.build_camera_from_config(
                    off_nadir_deg=10.0,
                    look_azimuth_deg=azimuth,
                    roll_deg=roll,
                )
                target_camera = blur_program.camera_for_sensor_vertical_offset(
                    base_camera, 0.0035
                )
                homography = blur_program.pose_homography(base_camera, target_camera)
                center = np.array([
                    base_camera["principal_x_px"],
                    base_camera["principal_y_px"],
                    1.0,
                ])
                moved = homography @ center
                displacement = moved[:2] / moved[2] - center[:2]
                self.assertLess(abs(displacement[0]), 0.01)
                self.assertGreater(abs(displacement[1]), 0.5)


if __name__ == "__main__":
    unittest.main()
