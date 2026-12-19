"""Generate motion-blur test images from a selected georeferenced mosaic."""
from __future__ import annotations

import json
import math
import queue
import sys
import tempfile
import threading
import webbrowser
from collections.abc import Callable
from datetime import datetime
from pathlib import Path
from typing import Any
import tkinter as tk
from tkinter import messagebox, ttk

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from config import (
    CAMERA_SENSOR_HEIGHT_PX,
    CAMERA_SENSOR_WIDTH_PX,
    TILT_INTERPOLATION,
    TILT_ROW_CHUNK,
    pose_tag,
)
from tilt import build_camera_from_config, render_camera

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
MOSAIC_DIR = REPOSITORY_ROOT / "assets" / "outputs_imageMosaicGenerator"
MOSAICS = {
    "full_1810": MOSAIC_DIR / "full_1810.tif",
    "full_spring2025": MOSAIC_DIR / "full_spring2025.tif",
}
OUTPUT_ROOT = REPOSITORY_ROOT / "test_images"
DEFAULT_ANGLE_PER_INCREMENT_DEG = 0.0035
MAX_EXPOSURE_SAMPLE_STEP_DEG = 0.0035
MAX_REFERENCE_PIXELS = 50_000_000


def camera_for_sensor_vertical_offset(
    base_camera: dict[str, Any],
    rotation_deg: float,
) -> dict[str, Any]:
    """Pitch about the rolled camera's right axis so smear stays sensor-vertical."""
    axis = base_camera["camera_right_ecef"]
    axis = axis / np.linalg.norm(axis)
    skew = np.array([
        [0.0, -axis[2], axis[1]],
        [axis[2], 0.0, -axis[0]],
        [-axis[1], axis[0], 0.0],
    ])
    angle = math.radians(rotation_deg)
    rotation = (
        np.eye(3) * math.cos(angle)
        + (1.0 - math.cos(angle)) * np.outer(axis, axis)
        + math.sin(angle) * skew
    )
    camera = dict(base_camera)
    camera["camera_forward_ecef"] = rotation @ base_camera["camera_forward_ecef"]
    camera["camera_up_ecef"] = rotation @ base_camera["camera_up_ecef"]

    latitude = math.radians(base_camera["subpoint_latitude_deg"])
    longitude = math.radians(base_camera["subpoint_longitude_deg"])
    up = np.array([
        math.cos(latitude) * math.cos(longitude),
        math.cos(latitude) * math.sin(longitude),
        math.sin(latitude),
    ])
    east = np.array([-math.sin(longitude), math.cos(longitude), 0.0])
    north = np.array([
        -math.sin(latitude) * math.cos(longitude),
        -math.sin(latitude) * math.sin(longitude),
        math.cos(latitude),
    ])
    forward = camera["camera_forward_ecef"]
    off_nadir = math.degrees(math.acos(float(np.clip(-np.dot(forward, up), -1.0, 1.0))))
    horizontal = forward - np.dot(forward, up) * up
    azimuth = math.degrees(math.atan2(float(np.dot(horizontal, east)),
                                      float(np.dot(horizontal, north)))) % 360.0
    camera["requested_off_nadir_deg"] = off_nadir
    camera["actual_off_nadir_deg"] = off_nadir
    camera["look_azimuth_deg"] = azimuth
    camera["actual_look_azimuth_deg"] = azimuth
    return camera


def camera_basis(camera: dict[str, Any]) -> np.ndarray:
    return np.column_stack((
        camera["camera_right_ecef"],
        camera["camera_up_ecef"],
        camera["camera_forward_ecef"],
    ))


def camera_intrinsics(camera: dict[str, Any]) -> np.ndarray:
    focal = camera["focal_length_px"]
    return np.array([
        [focal, 0.0, camera["principal_x_px"]],
        [0.0, -focal, camera["principal_y_px"]],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)


def pose_homography(reference_camera: dict[str, Any], target_camera: dict[str, Any]) -> np.ndarray:
    """Map pixels between views of the same ellipsoid-ground scene."""
    rotation = camera_basis(target_camera).T @ camera_basis(reference_camera)
    return camera_intrinsics(target_camera) @ rotation @ np.linalg.inv(camera_intrinsics(reference_camera))


def expanded_reference_bounds(
    reference_camera: dict[str, Any],
    target_cameras: list[dict[str, Any]],
) -> tuple[int, int, int, int]:
    width = reference_camera["sensor_width_px"]
    height = reference_camera["sensor_height_px"]
    image_corners = np.array([
        [0.0, 0.0, 1.0],
        [width - 1.0, 0.0, 1.0],
        [0.0, height - 1.0, 1.0],
        [width - 1.0, height - 1.0, 1.0],
    ], dtype=np.float64)
    all_source_corners = []
    for target_camera in target_cameras:
        inverse_homography = np.linalg.inv(pose_homography(reference_camera, target_camera))
        source_corners = image_corners @ inverse_homography.T
        if np.any(source_corners[:, 2] <= 0.0):
            raise ValueError("An exposure pose points outside the reference camera's visible hemisphere.")
        source_corners = source_corners[:, :2] / source_corners[:, 2, None]
        if not np.all(np.isfinite(source_corners)):
            raise ValueError("Could not calculate the reference image bounds for this blur angle.")
        all_source_corners.append(source_corners)

    corners = np.concatenate(all_source_corners)
    margin = 2
    left = max(0, int(math.ceil(-float(corners[:, 0].min()))) + margin)
    top = max(0, int(math.ceil(-float(corners[:, 1].min()))) + margin)
    right = max(0, int(math.ceil(float(corners[:, 0].max()) - (width - 1))) + margin)
    bottom = max(0, int(math.ceil(float(corners[:, 1].max()) - (height - 1))) + margin)
    return left, top, right, bottom


def alpha_weighted_average(
    accumulated_rgb: np.ndarray,
    accumulated_alpha: np.ndarray,
    sample_count: int,
) -> np.ndarray:
    """Average covered RGB samples and keep fractional exposure coverage in alpha."""
    height, width = accumulated_alpha.shape
    result = np.zeros((height, width, 4), dtype=np.uint8)
    covered = accumulated_alpha > 0
    for channel in range(3):
        channel_average = np.zeros((height, width), dtype=np.float32)
        np.divide(
            accumulated_rgb[:, :, channel],
            accumulated_alpha,
            out=channel_average,
            where=covered,
            casting="unsafe",
        )
        result[:, :, channel] = np.clip(np.rint(channel_average), 0, 255).astype(np.uint8)
    result[:, :, 3] = np.clip(
        np.rint(accumulated_alpha.astype(np.float32) / sample_count),
        0,
        255,
    ).astype(np.uint8)
    return result


def _json_safe(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {key: _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def generate_test_set(
    output_dir: Path,
    mosaic_key: str,
    start_tilt_deg: float,
    azimuth_deg: float,
    angle_per_increment_deg: float,
    increments: int,
    roll_deg: float = 0.0,
    roll_slice_index: int = 0,
    roll_slice_count: int = 1,
    progress_callback: Callable[[int, int, float], None] | None = None,
) -> dict[str, float]:
    if mosaic_key not in MOSAICS:
        raise ValueError(f"Unknown mosaic selection: {mosaic_key}")
    source_mosaic = MOSAICS[mosaic_key]
    if not source_mosaic.is_file():
        raise FileNotFoundError(f"Selected mosaic TIFF does not exist: {source_mosaic}")
    if not math.isfinite(angle_per_increment_deg) or angle_per_increment_deg <= 0:
        raise ValueError("Angle per increment must be finite and greater than zero.")
    if not math.isfinite(start_tilt_deg) or not 0 <= start_tilt_deg < 80:
        raise ValueError("Start tilt must be finite and in the range [0,80) degrees.")
    if not math.isfinite(azimuth_deg) or not 0 <= azimuth_deg < 360:
        raise ValueError("Azimuth must be finite and in the range [0,360) degrees.")
    if not math.isfinite(roll_deg) or not 0 <= roll_deg < 360:
        raise ValueError("Roll must be finite and in the range [0,360) degrees.")
    if increments < 1:
        raise ValueError("Increment count must be at least one.")

    total_blur_angle = angle_per_increment_deg * increments
    if not math.isfinite(total_blur_angle):
        raise ValueError("Total blur rotation must be finite.")

    samples_per_increment = max(
        1, math.ceil(angle_per_increment_deg / MAX_EXPOSURE_SAMPLE_STEP_DEG)
    )
    total_samples = samples_per_increment * increments
    base_camera = build_camera_from_config(
        off_nadir_deg=start_tilt_deg,
        look_azimuth_deg=azimuth_deg,
        roll_deg=roll_deg,
    )
    target_cameras = [
        camera_for_sensor_vertical_offset(
            base_camera,
            total_blur_angle * index / total_samples,
        )
        for index in range(total_samples + 1)
    ]
    if any(
        not math.isfinite(camera["actual_off_nadir_deg"])
        or camera["actual_off_nadir_deg"] >= 80.0
        for camera in target_cameras
    ):
        raise ValueError("The exposure path must stay below 80 degrees off-nadir.")
    left, top, right, bottom = expanded_reference_bounds(base_camera, target_cameras)
    width = base_camera["sensor_width_px"]
    height = base_camera["sensor_height_px"]
    reference_width = width + left + right
    reference_height = height + top + bottom
    if reference_width * reference_height > MAX_REFERENCE_PIXELS:
        raise ValueError(
            f"The required reference view is {reference_width}x{reference_height}, "
            f"exceeding the {MAX_REFERENCE_PIXELS:,}-pixel limit."
        )

    reference_camera = dict(base_camera)
    reference_camera["sensor_width_px"] = reference_width
    reference_camera["sensor_height_px"] = reference_height
    reference_camera["principal_x_px"] = base_camera["principal_x_px"] + left
    reference_camera["principal_y_px"] = base_camera["principal_y_px"] + top
    output_dir.mkdir(parents=True, exist_ok=True)
    base_pose_tag = pose_tag(start_tilt_deg, azimuth_deg, roll_deg)
    covered_fractions = []
    fully_covered_fractions = []
    with tempfile.TemporaryDirectory(prefix=".motion_blur_frames_", dir=output_dir) as temp_dir:
        temp_dir = Path(temp_dir)
        reference_path = temp_dir / "reference.png"
        reference_metadata = render_camera(
            source_mosaic,
            reference_path,
            temp_dir / "reference.tif",
            temp_dir / "reference.json",
            reference_camera,
            row_chunk=TILT_ROW_CHUNK,
            interpolation_name=TILT_INTERPOLATION,
        )
        reference_image = cv2.imread(str(reference_path), cv2.IMREAD_UNCHANGED)
        if (
            reference_image is None
            or reference_image.shape[:2] != (reference_height, reference_width)
            or reference_image.dtype != np.uint8
            or reference_image.ndim != 3
            or reference_image.shape[2] != 4
        ):
            raise ValueError(f"Rendered reference image must be RGBA with expected dimensions: {reference_path}")

        accumulated_rgb = np.zeros((height, width, 3), dtype=np.uint32)
        accumulated_alpha = np.zeros((height, width), dtype=np.uint32)
        for sample_index, camera in enumerate(target_cameras):
            angle = start_tilt_deg + total_blur_angle * sample_index / total_samples
            if progress_callback is not None:
                progress_callback(sample_index, total_samples, angle)
            frame = cv2.warpPerspective(
                reference_image,
                pose_homography(reference_camera, camera),
                (width, height),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=(0, 0, 0, 0),
            )
            frame_alpha = frame[:, :, 3].astype(np.uint32)
            np.add(accumulated_alpha, frame_alpha, out=accumulated_alpha)
            for channel in range(3):
                premultiplied = np.multiply(frame[:, :, channel], frame_alpha, dtype=np.uint32)
                np.add(accumulated_rgb[:, :, channel], premultiplied, out=accumulated_rgb[:, :, channel])

            if sample_index != 0 and sample_index % samples_per_increment != 0:
                continue
            step = sample_index // samples_per_increment
            frame_count = sample_index + 1
            blurred = alpha_weighted_average(accumulated_rgb, accumulated_alpha, frame_count)
            alpha = blurred[:, :, 3]
            covered_fraction = float(np.count_nonzero(alpha) / alpha.size)
            fully_covered_fraction = float(np.count_nonzero(alpha == 255) / alpha.size)
            covered_fractions.append(covered_fraction)
            fully_covered_fractions.append(fully_covered_fraction)
            image_path = output_dir / f"sim_{base_pose_tag}_blur_step_{step:02d}.png"
            metadata_path = output_dir / f"sim_metadata_{base_pose_tag}_blur_step_{step:02d}.json"
            if not cv2.imwrite(str(image_path), blurred, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                raise OSError(f"Could not write blurred image: {image_path}")

            metadata = dict(reference_metadata)
            metadata["pose_tag"] = base_pose_tag
            metadata["output_width"] = width
            metadata["output_height"] = height
            metadata["camera"] = _json_safe(base_camera)
            metadata["motion_blur"] = {
                "model": "uniform temporal integration about the rolled camera right axis",
                "motion_axis": "sensor_vertical",
                "fixed_satellite_position": True,
                "source_mosaic": str(source_mosaic.resolve()),
                "mosaic_selection": mosaic_key,
                "start_off_nadir_deg": start_tilt_deg,
                "end_off_nadir_deg": camera["actual_off_nadir_deg"],
                "end_look_azimuth_deg": camera["actual_look_azimuth_deg"],
                "look_azimuth_deg": azimuth_deg,
                "roll_deg": roll_deg,
                "roll_slice_index": roll_slice_index,
                "roll_slice_count": roll_slice_count,
                "increment_angle_deg": angle_per_increment_deg,
                "increment_number": step,
                "blur_angle_deg": angle_per_increment_deg * step,
                "is_unblurred_reference": step == 0,
                "approximate_pixel_displacement_at_center": (
                    math.tan(math.radians(angle_per_increment_deg * step))
                    * base_camera["focal_length_px"]
                ),
                "alpha_weighting": "RGB averages exclude transparent samples; alpha records exposure coverage.",
                "sample_count": frame_count,
                "sample_spacing_deg": total_blur_angle / total_samples,
                "covered_output_fraction": covered_fraction,
                "fully_covered_output_fraction": fully_covered_fraction,
            }
            metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
            print(
                f"Step {step}: {angle_per_increment_deg * step:.6g} deg "
                f"({frame_count} temporal samples): {image_path}"
            )
    return {
        "minimum_covered_fraction": min(covered_fractions),
        "minimum_fully_covered_fraction": min(fully_covered_fractions),
    }


def generate_test_matrix(
    output_dir: Path,
    mosaic_key: str,
    start_tilts_deg: list[float],
    azimuth_deg: float,
    angle_per_increment_deg: float,
    increments: int,
    roll_slices: int,
    progress_callback: Callable[[str, int, int, float], None] | None = None,
) -> dict[str, float]:
    if not start_tilts_deg:
        raise ValueError("At least one start tilt is required.")
    if len(set(start_tilts_deg)) != len(start_tilts_deg):
        raise ValueError("Start tilts must be unique.")
    if roll_slices < 1:
        raise ValueError("Roll slice count must be at least one.")
    if not math.isfinite(angle_per_increment_deg) or angle_per_increment_deg <= 0:
        raise ValueError("Angle per increment must be finite and greater than zero.")
    if not math.isfinite(azimuth_deg) or not 0 <= azimuth_deg < 360:
        raise ValueError("Azimuth must be finite and in the range [0,360) degrees.")
    if increments < 1:
        raise ValueError("Increment count must be at least one.")
    if not math.isfinite(angle_per_increment_deg * increments):
        raise ValueError("Total blur rotation must be finite.")
    for start_tilt in start_tilts_deg:
        if not math.isfinite(start_tilt) or not 0 <= start_tilt < 80:
            raise ValueError("Every start tilt must be finite and in the range [0,80) degrees.")

    covered_fractions = []
    fully_covered_fractions = []
    for start_tilt in start_tilts_deg:
        for roll_slice_index in range(roll_slices):
            roll_deg = 360.0 * roll_slice_index / roll_slices
            scenario_dir = output_dir / (
                f"nadir{_format_angle_for_path(start_tilt)}_"
                f"az{_format_angle_for_path(azimuth_deg)}_"
                f"roll{_format_angle_for_path(roll_deg)}"
            )
            scenario_label = (
                f"nadir {start_tilt:.6g}°, roll {roll_deg:.6g}° "
                f"({roll_slice_index + 1}/{roll_slices})"
            )
            coverage = generate_test_set(
                output_dir=scenario_dir,
                mosaic_key=mosaic_key,
                start_tilt_deg=start_tilt,
                azimuth_deg=azimuth_deg,
                angle_per_increment_deg=angle_per_increment_deg,
                increments=increments,
                roll_deg=roll_deg,
                roll_slice_index=roll_slice_index,
                roll_slice_count=roll_slices,
                progress_callback=(
                    None
                    if progress_callback is None
                    else lambda step, total, angle, label=scenario_label: progress_callback(
                        label, step, total, angle
                    )
                ),
            )
            covered_fractions.append(coverage["minimum_covered_fraction"])
            fully_covered_fractions.append(coverage["minimum_fully_covered_fraction"])

    return {
        "minimum_covered_fraction": min(covered_fractions),
        "minimum_fully_covered_fraction": min(fully_covered_fractions),
    }


def _format_angle_for_path(angle_deg: float) -> str:
    return f"{angle_deg:.10f}".rstrip("0").rstrip(".").replace(".", "p")


def main() -> int:
    root = tk.Tk()
    root.title("Generate motion blur")
    root.resizable(False, False)

    frame = ttk.Frame(root, padding=16)
    frame.grid(sticky="nsew")
    ttk.Label(frame, text="Mosaic source:").grid(row=0, column=0, sticky="w", pady=4)
    mosaic_var = tk.StringVar(value="full_1810")
    mosaic_select = ttk.Combobox(
        frame,
        textvariable=mosaic_var,
        values=tuple(MOSAICS),
        state="readonly",
        width=24,
    )
    mosaic_select.grid(row=0, column=1, sticky="ew", padx=(12, 0), pady=4)

    ttk.Label(frame, text="Start-tilts / off-nadir (grader):").grid(
        row=1, column=0, sticky="nw", pady=4
    )
    tilt_editor = ttk.Frame(frame)
    tilt_editor.grid(row=1, column=1, sticky="ew", padx=(12, 0), pady=4)
    tilt_rows_frame = ttk.Frame(tilt_editor)
    tilt_rows_frame.grid(row=0, column=0, sticky="w")
    tilt_entries: list[ttk.Entry] = []

    def remove_tilt_row(entry: ttk.Entry) -> None:
        if len(tilt_entries) <= 1:
            return
        row = entry.master
        tilt_entries.remove(entry)
        row.destroy()
        for index, remaining_entry in enumerate(tilt_entries):
            remaining_entry.master.grid(row=index, column=0, sticky="w", pady=2)

    def add_tilt_row(value: str = "") -> None:
        row = ttk.Frame(tilt_rows_frame)
        row.grid(row=len(tilt_entries), column=0, sticky="w", pady=2)
        entry = ttk.Entry(row, width=16)
        if value:
            entry.insert(0, value)
        entry.grid(row=0, column=0, sticky="w")
        ttk.Button(
            row,
            text="−",
            width=3,
            command=lambda current=entry: remove_tilt_row(current),
        ).grid(row=0, column=1, padx=(4, 0))
        tilt_entries.append(entry)

    add_tilt_row("0")
    ttk.Button(tilt_editor, text="+", width=3, command=add_tilt_row).grid(
        row=0, column=1, sticky="n", padx=(6, 0)
    )
    ttk.Label(frame, text="Azimuth (grader, 0-360):").grid(row=2, column=0, sticky="w", pady=4)
    azimuth_entry = ttk.Entry(frame, width=20)
    azimuth_entry.insert(0, "0")
    azimuth_entry.grid(row=2, column=1, sticky="ew", padx=(12, 0), pady=4)
    ttk.Label(frame, text="Blur pr. inkrement (grader):").grid(row=3, column=0, sticky="w", pady=4)
    angle_entry = ttk.Entry(frame, width=20)
    angle_entry.insert(0, str(DEFAULT_ANGLE_PER_INCREMENT_DEG))
    angle_entry.grid(row=3, column=1, sticky="ew", padx=(12, 0), pady=4)
    ttk.Label(frame, text="Antal inkrementer:").grid(row=4, column=0, sticky="w", pady=4)
    increment_entry = ttk.Entry(frame, width=20)
    increment_entry.insert(0, "3")
    increment_entry.grid(row=4, column=1, sticky="ew", padx=(12, 0), pady=4)
    ttk.Label(frame, text="Antal roll-slices:").grid(row=5, column=0, sticky="w", pady=4)
    roll_slices_entry = ttk.Entry(frame, width=20)
    roll_slices_entry.insert(0, "1")
    roll_slices_entry.grid(row=5, column=1, sticky="ew", padx=(12, 0), pady=4)

    status = tk.StringVar(
        value=(
            "Hver start-tilt og roll-slice giver sin egen billedserie. "
            "Bluraksen følger kameraets sensorvertikale retning."
        )
    )
    ttk.Label(frame, textvariable=status, wraplength=440).grid(
        row=6, column=0, columnspan=2, sticky="w", pady=(8, 12)
    )
    run_queue: queue.Queue[tuple[str, Any]] = queue.Queue()
    output_dir: Path | None = None
    running = False

    def run_generation() -> None:
        nonlocal output_dir, running
        try:
            mosaic_key = mosaic_var.get()
            start_tilts = [
                float(entry.get().strip().replace(",", "."))
                for entry in tilt_entries
            ]
            azimuth = float(azimuth_entry.get().strip().replace(",", "."))
            angle_text = angle_entry.get().strip().replace(",", ".")
            angle = float(angle_text)
            increments = int(increment_entry.get().strip())
            roll_slices = int(roll_slices_entry.get().strip())
            if mosaic_key not in MOSAICS:
                raise ValueError("Vælg en gyldig mosaikkilde.")
            if not start_tilts:
                raise ValueError("Indtast mindst én start-tilt.")
            if len(set(start_tilts)) != len(start_tilts):
                raise ValueError("Start-tilts skal være unikke.")
            for index, start_tilt in enumerate(start_tilts, start=1):
                if not math.isfinite(start_tilt) or not 0 <= start_tilt < 80:
                    raise ValueError(
                        f"Start-tilt #{index} skal være mellem 0° (inkl.) og 80° (ekskl.)."
                    )
            if not math.isfinite(azimuth) or not 0 <= azimuth < 360:
                raise ValueError("Azimuth skal være mellem 0° (inkl.) og 360° (ekskl.).")
            if not math.isfinite(angle) or angle <= 0:
                raise ValueError("Vinklen pr. inkrement skal være et positivt tal.")
            if increments < 1:
                raise ValueError("Antal inkrementer skal være mindst 1.")
            if roll_slices < 1:
                raise ValueError("Antal roll-slices skal være mindst 1.")
            if not MOSAICS[mosaic_key].is_file():
                raise FileNotFoundError(f"Mosaikken findes ikke:\n{MOSAICS[mosaic_key]}")
        except (ValueError, FileNotFoundError) as exc:
            messagebox.showerror("Ugyldig indtastning", str(exc), parent=root)
            return

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_output_dir = OUTPUT_ROOT / (
            f"motion_blur_{mosaic_key}_az{_format_angle_for_path(azimuth)}_"
            f"roll_slices{roll_slices}_{_format_angle_for_path(angle)}deg_"
            f"x{increments}_{stamp}"
        )
        output_dir = run_output_dir
        running = True
        generate_button.configure(state="disabled")
        status.set(f"Rendrer reference fra {mosaic_key}...")

        def worker() -> None:
            try:
                coverage = generate_test_matrix(
                    output_dir=run_output_dir,
                    mosaic_key=mosaic_key,
                    start_tilts_deg=start_tilts,
                    azimuth_deg=azimuth,
                    angle_per_increment_deg=angle,
                    increments=increments,
                    roll_slices=roll_slices,
                    progress_callback=lambda scenario, step, total, current_angle: run_queue.put(
                        (
                            "progress",
                            f"{scenario}: sample {step}/{total}, "
                            f"tilt {current_angle:.6g}°",
                        )
                    ),
                )
                run_queue.put(("complete", (str(run_output_dir), coverage)))
            except Exception as exc:
                run_queue.put(("error", str(exc)))

        threading.Thread(target=worker, daemon=True).start()
        root.after(100, poll_queue)

    def poll_queue() -> None:
        nonlocal running
        latest_message = None
        while True:
            try:
                latest_message = run_queue.get_nowait()
            except queue.Empty:
                break
        if latest_message is None:
            if running:
                root.after(100, poll_queue)
            return

        kind, value = latest_message
        if kind == "progress":
            status.set(value)
            root.after(100, poll_queue)
            return

        running = False
        generate_button.configure(state="normal")
        if kind == "complete":
            output_path, coverage = value
            covered_percent = 100.0 * coverage["minimum_covered_fraction"]
            full_percent = 100.0 * coverage["minimum_fully_covered_fraction"]
            coverage_text = (
                f"Mindst delvist dækket: {covered_percent:.1f}%\n"
                f"Helt dækket: {full_percent:.1f}%"
            )
            status.set(f"Færdig. Billeder gemt i:\n{output_path}\n{coverage_text}")
            open_folder_button.configure(state="normal")
            message = f"Billederne er gemt i:\n{output_path}\n\n{coverage_text}"
            if coverage["minimum_fully_covered_fraction"] < 0.999:
                messagebox.showwarning(
                    "Færdig - mosaikken dækker ikke alle pixels helt",
                    f"{message}\n\nGennemsigtige/no-data pixels er markeret i PNG'ens alpha-kanal.",
                    parent=root,
                )
            else:
                messagebox.showinfo("Færdig", message, parent=root)
        else:
            status.set("Genereringen fejlede.")
            messagebox.showerror("Generering fejlede", value, parent=root)

    def open_output_folder() -> None:
        if output_dir is not None:
            webbrowser.open(output_dir.resolve().as_uri())

    generate_button = ttk.Button(frame, text="Generate motion blur", command=run_generation)
    generate_button.grid(row=7, column=0, sticky="ew", pady=(0, 4))
    open_folder_button = ttk.Button(
        frame, text="Åbn outputmappe", command=open_output_folder, state="disabled"
    )
    open_folder_button.grid(row=7, column=1, sticky="ew", padx=(12, 0), pady=(0, 4))
    angle_entry.focus_set()
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
