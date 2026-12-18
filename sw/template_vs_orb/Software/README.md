# Template matching vs ORB

## Python setup

From the ORB322 root, run `cd sw/template_vs_orb/Software`. Run the remaining
commands in this directory.

On Windows, run these commands in PowerShell with Python 3.12 installed.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

To use the `python` commands below, run `.\.venv\Scripts\Activate.ps1` or
replace `python` with `.\.venv\Scripts\python.exe`.

On Linux or macOS, use Python 3.12 and run the following commands.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## Quantitative comparison

Run both detectors sequentially on the same 100 seeded rotations, with the same
scene, target, scale, warmup count and OpenCV thread setting:

```powershell
python compare.py --runs 100 --warmup 3 --seed 0 --scale 0.15 --threads 1
```

Each run creates a folder under `comparison_results/` with a Danish `report.md`,
`comparison.png`, `summary.csv`, per-attempt `trials.csv`, and `results.json`
containing configuration, versions and input/code hashes. Use `--output-dir PATH`
to choose a new folder, or `--angles 0 30 90 180 270` for specific rotations.
Existing output folders are never overwritten.

The report compares localization success, overlap (IoU), center and circular
angle errors, and mean/median/p95 detection time. It also reports the fraction
of visible targets correctly localized within 5 scaled pixels and 5 degrees
(`--max-center-error` and `--max-angle-error`). Failed attempts remain in
success rates and timings; error magnitudes describe successful localizations.
Setup, image rotation, validation and export are outside the detection timer.

This tests the existing implementations on one known scene, including the
contextual template bank. It does not measure generalization to new scenes or
ZedBoard execution speed. See the generated report for the effect of different
polygon geometries on IoU.

## Shared live comparison

Run the shared live comparison from the project root:

```powershell
python live.py
```

One window shows the continuously rotating source, ORB and template matching.
The default source video targets 30 FPS and rotates at 30 degrees per second.
Both detectors receive the same source video, target region and image scale
(`0.15` by default). Template matching uses `TM_SQDIFF` with a prepared
bank of 72 rotations.

- **Space** pauses or resumes the video.
- **Q**, **Esc**, or closing the window stops playback.
- Green outlines show the expected target; orange outlines show detections.
- Frame numbers, angles and age identify each processed result.

Each detector runs asynchronously in its own background worker. ORB can keep
updating while template matching is still processing an older frame. Each
worker keeps only its newest pending source frame, dropping superseded frames
instead of building a queue. The methods can therefore show different frame
numbers and update at different rates. Every panel retains its own processed
image, angle and result age; an old box is never drawn on a newer source image.

Change playback speed or scale:

```powershell
python live.py --fps 30 --degrees-per-second 15 --scale 0.07
```

To use a different scene or target, supply `--scene PATH --template PATH`.
An independent, original-resolution template match establishes the reference
before playback. `--reference-top-left X Y` supplies a verified crop location
in original pixels instead. Each processed detection is checked against the
known rotation, requiring a valid polygon, the expected center inside it and
IoU of at least 0.5. `--min-iou` changes this threshold.

Record the processed detections, annotated images and final preview:

```powershell
python live.py --duration 15 --output-dir live_results/demo
```

Recording covers each method's processed frames, including failed detections.
Source video frames skipped by a worker are not recorded as detections. CSV
rows are written as results finish, with different frame counts per method.
Use the detector name and frame number to identify and align results.
The folder contains `live_validation.csv`, one PNG per detector and processed
frame, and `preview.png` showing the final shared view.
Generation, validation, drawing, waiting and file writing are outside the
reported detection times.
Live times reflect concurrent execution; use batch mode for isolated timings.

Run a finite simulation without opening a window:

```powershell
python live.py --headless --frames 30 --output-dir live_results/check
```

## Shared generator and individual programs

`simulation.py` owns scene rotation, affine point transforms and both sources:

- `random_rotation_frames(...)` produces repeatable benchmark frames from a
  seed or an explicit angle list.
- `RotationVideo(...).frame_at(seconds)` produces smooth video frames at a
  known simulation time. Every frame rotates the original scene, preventing
  accumulated interpolation blur.

Both batch programs consume this generator. Equal source images, scale, seed
and trial count produce identical input frames. Existing batch output and
statistics remain available:

```powershell
python orb/main.py --scale 0.15 --runs 100 --seed 0
python templateMatching/main.py --scale 0.15 --runs 100 --seed 0
```

Template matching runs one selected method per frame in both live and batch
mode. `DEFAULT_METHOD` in `templateMatching/main.py` is `TM_SQDIFF`; `--method`
selects a different single method. It still checks the rotated templates, using
the minimum difference score. The supported-method list only defines valid
choices; it does not cause all methods to run.

Their batch defaults retain their existing template crops and banks. Use the
shared live comparison for one common target region. To run one detector live:

```powershell
python orb/main.py --live
python templateMatching/main.py --live --scale 0.15
```

The Python dependencies are `opencv-python`, `numpy` and `matplotlib`.

## Verification

```powershell
python -m unittest test_simulation test_live test_compare orb.test_main templateMatching.test_main
```
