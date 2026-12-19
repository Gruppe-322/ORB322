# rBRIEF 

Bit-exact software reference for the FPGA blocks (`patch_reader.vhd` + `rbrief.vhd`).
For every keypoint it computes the orientation (intensity centroid) and the 256-bit rBRIEF descriptor,
**exactly** the way the hardware does it.

## How it computes
For each keypoint `(x, y)`:
1. **31×31 patch** around the keypoint, raw pixels (no smoothing).
2. **Orientation (intensity centroid):**
   - Sum over all pixels inside a circle with radius 15 (`dx² + dy² ≤ 225`):
     `m10 = Σ dx · I`, `m01 = Σ dy · I`
   - `angle = atan2(m01, m10)` in degrees (0–360, y points down).
   - Rounded to the nearest of **30 angle steps** (12° each): `step = round(angle / 12) mod 30`.
3. **rBRIEF:** 256 tests using the ORB pattern (`bit_pattern_31`).
   - Each point is rotated to the angle step, rounded (half up) and **clamped to ±15**.
   - Bit `t` = 1 if `pixel_A < pixel_B`.

## Must match the hardware
These must be identical to `orb_pkg.vhd` and `rbrief_pkg.vhd`:
- `PATCH_SIZE = 31`, `PATCH_HALF = 15`, `N_ANGLE_STEPS = 30`, `N_TESTS = 256`
- The pattern table, the rounding (`floor(v + 0.5 + 1e-9)`) and the clamping.

If any of them is changed in VHDL, change it here too.

## Build
Requires MSYS2 (UCRT64) with GCC and OpenCV (see the FAST README).

```powershell
g++ oFAST.cpp -o oFAST.exe -IC:/msys64/ucrt64/include/opencv5 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs
```
> Use `opencv4` in the include path if that is the version you have.

## Run
`fast_keypoints.txt` (from the FAST program) must be in the same folder:
```powershell
.\oFAST.exe ..\..\assets\<image>.png fast_keypoints.txt
```
Keypoints whose patch would go outside the image are skipped.

## Output
- `golden_descriptors.txt` – readable list, one line per keypoint:
  ```
  x y angle_step descriptor
  280 33 3 c1b0a54481ffc843617a297e647651db39e23fff910330c26720782e2e23f0ea
  ```
  The descriptor is the 8 descriptor words (bits 0–31 first) as 64 hex characters.

- `golden_fpga_words.txt` – exactly the 9 words the FPGA sends per keypoint, one per line:
  ```
  03021118    keypoint word: [28:24] angle step, [23:12] y, [11:0] x
  c1b0a544    descriptor bits 0–31
  81ffc843    descriptor bits 32–63
  ...         (8 descriptor words in total)
  ```
  Compare this file directly with the FPGA / simulation output.

## Blur batch test

`Blur_test.cpp` runs the existing `orb_run` executable once for every generated
`sim_*_blur_step_*.png` image under a supplied directory. It does not contain
or modify the FAST, oFAST, rBRIEF, matching or attitude algorithms. Build it
beside `orb_run`:

```bash
g++ -std=c++17 -O2 -Wall -Wextra Blur_test.cpp -o Blur_test
sudo ./Blur_test ../../test_images/your_motion_blur_run_folder
```

For each image, the JSON sidecar supplies the satellite subpoint latitude,
longitude and altitude. `Blur_test` passes these to `orb_run` in that order
after the image path. It requires an `orb_run` build that supports
`orb_run image.png latitude longitude [altitude_m]` and confirms the reported
position before accepting results; an executable that ignores or rejects the
coordinates causes the batch to stop.

The generated images' JSON sidecars also provide the entered start tilt as the
reference value. Results are saved under `Blur_test_results/` in the input folder:

- `results.csv` has one row per image with blur step, roll, keypoints, template
  count, nadir estimate, absolute error from the entered start tilt and a
  compact summary of each template's matches, retained points and center.
- `averages.csv` includes averages by start tilt + roll over blur steps, and
  by start tilt + blur step over roll slices. It also summarizes template
  detection rates and match counts. Step 00 is included as the unblurred
  reference.

`Blur_test` calls the already-built `orb_run` and does not duplicate its
algorithms. `orb_run` writes one `output.jpg` in `Blur_test_results/`, which is
overwritten on each run. The CSV error compares nadir-angle magnitudes only;
the existing `orb_run` attitude method is unchanged.

From the repository root, generate the LaTeX report with:

```bash
python tests/generate_blur_tables.py tests/results.csv
```

In addition to the per-scenario tables, this writes
`tests/latex_tables/blur_matrix_tables.tex`. Its matrices use start tilt for
columns and blur angle for rows. For each dataset, the tables report attitude
determinations within 5 degrees, mean absolute attitude error, worst absolute
attitude error, and average detected templates per image. The attitude
determination counts are shown out of the number of roll observations (five in
the current test set); the mean template count is described relative to the
available templates. Captions identify each image set by its acquisition
timing relative to the template imagery, rather than by internal mosaic key.
Generation stops if any unblurred scenario has a mean attitude error greater
than 5 degrees.
