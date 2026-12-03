# rBRIEF 

Bit-exact software reference for the FPGA blocks (`patch_reader.vhd` + `rbrief.vhd`).
For every keypoint it computes the orientation (intensity centroid) and the 256-bit rBRIEF descriptor,
**exactly** the way the hardware does it.

> **Looking for the full ORB program on the board?** It is in [`sw/orb_run/`](../orb_run/)
> (FAST, oFAST, rBRIEF + matching on the FPGA, landmarks, attitude, `output.png`).
> Build it on the ZedBoard with `make` in that folder. The old `oFAST.cpp` and
> `test_attitude.cpp` that were here have moved there.

## Files

| File | What it is |
|---|---|
| `rBRIEF.cpp` | Golden model (PC): computes orientation and descriptors exactly like the hardware |
| `rBRIEF_run.cpp` | Board program: runs only the rBRIEF hardware on `image.raw` + `keypoints.bin` and saves `fpga_words.txt` |
| `fast_keypoints.txt`, `image.raw`, `descriptors.txt`, `fpga_words.txt` | Example input and output |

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
g++ rBRIEF.cpp -o rBRIEF.exe -IC:/msys64/ucrt64/include/opencv5 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs
```
> Use `opencv4` in the include path if that is the version you have.

## Run
`fast_keypoints.txt` (from the FAST program) must be in the same folder:
```powershell
.\rBRIEF.exe ..\..\assets\<image>.png fast_keypoints.txt
```
Keypoints whose patch would go outside the image are skipped.

## Output
- `descriptors.txt` – readable list, one line per keypoint:
  ```
  x y angle_step descriptor
  280 33 3 c1b0a54481ffc843617a297e647651db39e23fff910330c26720782e2e23f0ea
  ```
  The descriptor is the 8 descriptor words (bits 0–31 first) as 64 hex characters.

- `fpga_words.txt` – exactly the 9 words the FPGA sends per keypoint, one per line:
  ```
  03021118    keypoint word: [28:24] angle step, [23:12] y, [11:0] x
  c1b0a544    descriptor bits 0–31
  81ffc843    descriptor bits 32–63
  ...         (8 descriptor words in total)
  ```
  Compare this file directly with the FPGA / simulation output.

- `image.raw` and `keypoints.bin` – the picture and keypoints in the format
  `rBRIEF_run` loads into DDR on the board. `keypoints.bin` is not in Git
  (`.gitignore` skips `*.bin`): run `rBRIEF.exe` to make it.

## Test the hardware on the board
Copy `image.raw`, `keypoints.bin` and `rBRIEF_run.cpp` to the board, then:
```sh
g++ -O2 rBRIEF_run.cpp -o rbrief_run
./rbrief_run          # as root, writes fpga_words.txt
```
`fpga_words.txt` from the board must be identical to the one `rBRIEF.exe` made on the PC.
