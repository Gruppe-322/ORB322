# Test B – Degraded imagery

**Requirements:** F5 (clouds), F6 (low light), T7 (motion blur), scored with F1, F4 and T3
**Purpose:** Check that the system still works when the picture gets worse. Each part takes a subset of
the Test A pictures, degrades it, and measures the success rate.

| Part | Software | Output |
|---|---|---|
| Clouds (F5) | **`render_cloud_set.py`** | `test_images/req_B/cloud50_soft` |
| Random blocking (2–6 of 8) | **`render_random_block_set.py`** (from `attitude_azimuth`) | `test_images/attitude_azimuth_blocked` |
| Low light (F6) | existing `tools/imageMosaicGenerator/render_night_set.py` | `test_images/night/light*` |
| Motion blur (T7) | **`render_blur_set.py`** | `test_images/req_B/blur_exp10ms` |

## Run

```
python render_cloud_set.py                       # 50 % of candidates covered, soft clouds
python render_cloud_set.py --mode hard
python render_cloud_set.py --coverage 0.75       # beyond the requirement: where does it break?
python render_blur_set.py --exposure-ms 10       # set the shutter time T7 ends up with
python render_random_block_set.py               # random 2-6 landmarks blocked per picture, at least 2 left
python render_random_block_set.py --mode block --variants 3

# run test_1_main on each folder, then:
python ../common/analyse.py --run cloud50.csv ../../test_images/req_B/cloud50_soft --group-by nadir
python ../common/analyse.py --run night10.csv ../../test_images/night/light10 --run night5.csv ../../test_images/night/light5
python ../common/analyse.py --run blur.csv ../../test_images/req_B/blur_exp10ms \
    --group-by meta:requirement_test.axis meta:requirement_test.omega_deg_s
```

## Pass criteria

A picture counts as a success when it has ≥2 correct landmarks and ≤5° error.

- **F5, F6:** `success_pct` ≥ 95 (your own choice of threshold, set with `--pass-rate`).
- **T7:** ω_max is the largest `omega_deg_s` that still PASSes, for each axis. Convert it to rad/s and put
  it into T7 together with the shutter time.
- **Every part:** `false_valid` = 0. A picture that fails must be flagged (`ok=0`), not given a wrong
  attitude. That is the I2 check in Test C.

## Notes

- **Clouds:** A candidate landmark is one whose whole box is inside the picture. Pictures with fewer
  than 4 candidates are skipped, as F5 requires. The covered landmarks are listed in the metadata
  (`requirement_test.occluded`), and `analyse.py` reports `found_through_cloud`: covered landmarks that
  were still found correctly. Use `--opacity 0.6` for thin cloud.
- **Random blocking:** Each picture gets k random blocked candidates, k between 2 and 6 but never so
  many that fewer than 2 candidates are left (`--keep-visible`). With all 8 in view that is exactly 2–6.
  Pictures with fewer than 4 candidates are skipped. Score per k with
  `--group-by meta:requirement_test.n_blocked`. `--mode block` uses flat grey squares instead of cloud.
- **Blur:** The blur is centred on the true pose, so the metadata pose is still the truth.
  For pitch/yaw, blur in pixels = ω·t_exp·f_px (f_px = 16129). Roll blur is 0 at the image centre and
  largest in the corners.
