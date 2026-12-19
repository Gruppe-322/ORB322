# Test A – Attitude accuracy & geometry

**Requirements:** F1, F3, F4, T3, T4, I3, I4
**Purpose:** Check that the attitude is within ±5° over every pose the satellite must handle.

| Sweep | Requirement | Pictures | Software |
|---|---|---|---|
| 1. Off-nadir 0–15° (+20–50° to characterize) | T4 | `test_images/attitude_20rolls`, `attitude_45_50` | existing `render_attitude_set.py` |
| 2. Roll 0–342° | I3 | same | existing |
| 3. Azimuth | – | `test_images/attitude_azimuth` | existing |
| 4. Altitude 450–650 km | I4 | `test_images/req_A_altitude` | **`render_altitude_set.py`** |
| 5. Position error 0–50 km | F3 | any of the sets above | **`test_position_error.cpp`** |

## Run

```
# sweeps 1-3 (already done): score the existing results per tilt
python ../common/analyse.py --run ../../test_images/attitude_20rolls/CSV/results_hw.csv ../../test_images/attitude_20rolls --group-by nadir

# sweep 4
python render_altitude_set.py
../../sw/rBRIEF/test_1_main --sw --csv altitude.csv --landmarks-csv altitude_lm.csv ../../test_images/req_A_altitude
python ../common/analyse.py --run altitude.csv ../../test_images/req_A_altitude --group-by meta:camera.altitude_m nadir

# sweep 5 (build command at the top of the .cpp)
./test_position_error --sw --csv position_error.csv ../../test_images/attitude_20rolls
```

## Pass criteria

- Sweeps 1–4 within ±15° off-nadir: `success_pct` = 100 (every picture ≤5° error with ≥2 correct landmarks).
- Sweep 5: report the largest position error where every estimate is still ≤5°. That number is the
  requirement on how precise the position from AAUSAT6 must be (F3).
  The `north` direction is roughly along-track and `east` roughly cross-track for AAUSAT6's near-polar orbit.
