# Requirement tests

Software for verifying the system requirements (chapter 3.2). The tests are grouped so that one
setup or one data set verifies several requirements at once.

| Folder | Test | Requirements |
|---|---|---|
| [A_attitude_accuracy](A_attitude_accuracy/) | Attitude accuracy & geometry | F1, F3, F4, T3, T4, I3, I4 |
| [B_degraded_imagery](B_degraded_imagery/) | Clouds, low light, motion blur | F5, F6, T7 (+ F1, F4, T3) |
| [C_integrity](C_integrity/) | Never output a wrong attitude | I2, F4 (+ F5 failure case) |
| [D_performance_power](D_performance_power/) | Latency, throughput, power, HW = SW | T2, T5, T6, F2, I1, B1 |
| [E_end_to_end](E_end_to_end/) | Camera → memory → FPGA → storage | F7, B2, F1, F2 |
| [F_inspection](F_inspection/) | Size, temperature, board (no software) | T1, E1, B1 |
| [common](common/) | Shared helpers + `analyse.py` (scoring) | – |

## How the pieces fit

The existing tools stay where they are, and these tests use them:

- **Pictures:** `tools/imageMosaicGenerator/render_attitude_set.py` (pose sweeps) and
  `render_night_set.py` (low light). The new generators here start from those pictures
  (`test_images/attitude_20rolls` by default) or call `tilt.py` themselves.
- **Running the pipeline:** `sw/rBRIEF/test_1_main.cpp`. It is unchanged. Every generated picture
  keeps the `sim_<tag>.png` + `sim_metadata_<tag>.json` naming, so `test_1_main` runs on it directly.
- **Scoring:** [common/analyse.py](common/analyse.py) reads `test_1_main`'s `results.csv` plus the metadata.
  It adds what `test_1_main` does not compute: success (≤5° and ≥2 correct), false valid,
  landmarks found through cloud, and latency statistics.
- **Two C++ tests** (`test_position_error.cpp`, `test_integrity.cpp`) `#include "test_1_main.cpp"`,
  so they test exactly the same code. Build them with `-I../../sw/rBRIEF`, or copy them next to
  `test_1_main.cpp` on the board.

The landmark table (names, sizes, lat/lon) is read straight from `test_1_main.cpp` by
`common/testlib.py`, so a new template only needs to be added in one place.

## Typical workflow

```
# 1. PC: make the pictures (Python, same environment as tools/imageMosaicGenerator)
python requirement_tests/B_degraded_imagery/render_cloud_set.py

# 2. PC (--sw) or board (--hw, after copying the folder): run the pipeline
./test_1_main --sw --csv cloud50.csv --landmarks-csv cloud50_lm.csv test_images/req_B/cloud50_soft

# 3. PC: score against the requirements
python requirement_tests/common/analyse.py --run cloud50.csv test_images/req_B/cloud50_soft --group-by nadir
```

All generated pictures go to `test_images/req_*` (git-ignored like the other test pictures; only `.csv`
results are tracked). Each set gets a `SHA256SUMS` file, so a copy on the board can be checked with
`sha256sum -c SHA256SUMS`. A picture is about 19 MB, and each generator prints the size before it starts.

## Pass criteria used

| Quantity | Default | Source |
|---|---|---|
| Max attitude error | 5° | T3 |
| Min correct landmarks | 2 | F4 |
| Success rate for "works" | 95 % | Our own choice; the requirements give none (`analyse.py --pass-rate`) |
| False valid | 0 | I2 |
| Latency / rate / power | 2 s / 4 Hz / 6 W | T5 / T6 / T2 |
