# Test C – Integrity: never output a wrong attitude

**Requirements:** I2, F4 (geometry), F5 (when it fails)
**Purpose:** Check that the system says "no valid attitude" instead of outputting one that looks valid
but is wrong.

| Part | Software |
|---|---|
| Negative pictures (black, noise, sea, overcast, shuffled tiles, mirrored, 1 landmark, closest pair) | **`render_negative_set.py`** |
| Attitude step on synthetic landmarks: wrong matches, 1 landmark, near-collinear pairs, F4 separation sweep | **`test_integrity.cpp`** |
| Failed pictures from Test B | the same `analyse.py` output, column `false_valid` |

## Run

```
python render_negative_set.py
../../sw/rBRIEF/test_1_main --sw --csv negative.csv --landmarks-csv negative_lm.csv ../../test_images/req_C_negative
python ../common/analyse.py --run negative.csv ../../test_images/req_C_negative \
    --group-by meta:requirement_test.variant --list-false-valid

# build command at the top of the .cpp
./test_integrity
```

## Pass criteria

- `false_valid` = 0 in every row, and every rejected picture has a reason in the `error` column.
- `test_integrity` exits with 0 failures.
- Part 2 of `test_integrity` gives the smallest landmark separation (in pixels/degrees) that keeps the
  error ≤5° at a realistic centre error. Use it as the "non-collinear" limit in F4.

## Findings from the first run (2026-12-09)

**`test_integrity`:** 7/8 cases pass.

- "2 landmarks, 1 wrong" gives a **false valid** (30° error with ok=1). With exactly 2 landmarks,
  `estimate_attitude_ransac()` cannot detect a wrong match: TRIAD always fits 2 vectors, so both
  become inliers.
- The pair is only rejected when the cross product is < 1e-9, which practically never happens.

**Part 2 (F4 separation sweep):** With 5 px centre error, two landmarks need to be about 200 px
(0.7°) apart to stay within 5° in ~99 % of cases.

**Negative set (one source picture):**

- `shuffled` gives a **false valid**: 8 landmarks found, only 2 correct, 5.7° error with ok=1.
- All other variants were correctly refused.

**Existing hardware results (`attitude_20rolls/CSV/results_hw.csv`):** `analyse.py` shows false valids
at 35°, 40° and 45° off-nadir (up to 50° error with ok=1). Outside T4's ±15°, but still an I2 finding.

**Possible fix:** a minimum separation angle, and/or ≥3 landmarks with a residual check before ok=1.
