# Data for the attitude accuracy test

These six files contain all the measurements used in the report section "Test of attitude accuracy".
They are unchanged copies of the output from the test program.

| Condition | Mosaic captured | One row per image (135) | One row per image and landmark (1080) |
|---|---|---|---|
| 1810 | 18 October 2026 | `1810_images.csv` | `1810_landmarks.csv` |
| Spring | 22 March 2025 | `spring_images.csv` | `spring_landmarks.csv` |
| Drought | 7 July 2018 | `drought_images.csv` | `drought_landmarks.csv` |

## Where the data comes from

1. **Satellite images:** Sentinel-2 images from the Copernicus programme, combined into one mosaic of
   Northern Jutland per condition with `tools/imageMosaicGenerator/create_mosaic.py`
   (34.1 m per pixel). The capture dates are as stated in the report.
2. **Simulated camera images:** 135 images per mosaic, rendered with the geometry of the Sony IMX477
   camera (25 mm lens, 4056 x 3040 pixels) at 550 km altitude. Each image has a metadata file with its
   true position and attitude.
3. **Measurements:** every image was processed on the ZedBoard with `sw/rBRIEF/test_1_main.cpp` in
   FPGA mode (`mode` = `hw`). The program compares the result with the metadata and writes the CSV files.

Contains modified Copernicus Sentinel data 2018, 2025 and 2026.

## Original files

| Copy | Original in `test_images/` |
|---|---|
| `1810_images.csv` | `attitude_1810/CSV/results_hw.csv` |
| `1810_landmarks.csv` | `attitude_1810/CSV/landmarks_hw.csv` |
| `spring_images.csv` | `attitude_spring2025/CSV/results_hw.csv` |
| `spring_landmarks.csv` | `attitude_spring2025/CSV/landmarks_hw.csv` |
| `drought_images.csv` | `attitude_drought/CSV/drought.csv` |
| `drought_landmarks.csv` | `attitude_drought/CSV/drought_lm.csv` |

## Most important columns

**`*_images.csv`**

| Column | Meaning |
|---|---|
| `nadir_true_deg`, `azimuth_deg`, `roll_deg` | True tilt, azimuth and roll |
| `ok` | 1 if an attitude was output, 0 if the image was rejected (reason in `error`) |
| `att_err_deg` | Attitude error (the angle theta in the report) |
| `err_x_deg`, `err_y_deg`, `err_roll_deg` | The error split into the three camera axes |
| `n_found`, `n_correct`, `n_inliers` | Landmarks found, found correctly, and accepted by RANSAC |
| `t_*_ms` | Processing times |

**`*_landmarks.csv`**

| Column | Meaning |
|---|---|
| `template` | Name of the landmark |
| `in_frame` | 1 if the landmark is inside the image |
| `true_x`, `true_y` / `center_x`, `center_y` | True / estimated position in pixels |
| `px_err` | Distance between the two |
| `found`, `correct`, `inlier` | Found, within half the template size, accepted by RANSAC |

## How the report classifies an image

- **Correct:** `ok` = 1, `att_err_deg` <= 5 and `n_correct` >= 2
- **Rejected:** `ok` = 0
- **False valid:** `ok` = 1, but not correct

The required range is the rows with `nadir_true_deg` <= 15 (60 images per condition).

**Note:** do not save the files from Excel with Danish settings, as it can change the decimal numbers.
