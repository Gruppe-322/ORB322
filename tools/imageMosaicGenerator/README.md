# Static satellite-camera simulation (four Python scripts)

The production workflow consists of four Python scripts: `config.py`, `create_mosaic.py`, `tilt.py`, and `crop.py`.

Stage 2 renders a static pinhole camera against the WGS84 ellipsoid. The satellite is stationary during an exposure. Its position is defined by a WGS84 ground subpoint and ellipsoidal altitude; its camera attitude is defined by off-nadir angle, look azimuth and roll. This project does not propagate an orbit and does not require SatKit.

## Architecture

1. `create_mosaic.py`: discovers Sentinel-2 SAFE products, creates a georeferenced RGB mosaic GeoTIFF and matching PNG. Visual mode selects native `TCI_10m` imagery and excludes preview/quality files.
2. `tilt.py`: defines the static camera pose, intersects every sensor pixel ray with the WGS84 ellipsoid, transforms ground coordinates into the source mosaic CRS, samples the mosaic and writes a fixed 4056x3040 camera PNG/GeoTIFF plus JSON camera metadata. The off-nadir, look-azimuth and roll values are embedded in all three output file names (see *Output file naming*).
3. `crop.py`: projects a requested WGS84 coordinate into the saved camera image and crops around it. Its input and output file names carry the same pose tag. If the target is outside the mosaic, camera field of view or valid source coverage, it stops with an explicit error. Cropping cannot recover unseen ground.

## Repository contents

The repository contains the four main workflow scripts, test-image utilities, configuration and project documentation:

- `config.py` — shared runtime settings.
- `create_mosaic.py` — full-extent Sentinel-2 mosaic and display PNG.
- `tilt.py` — static camera projection onto the WGS84 ellipsoid.
- `crop.py` — optional geographic crop of the camera image.
- `blur_program.py` — GUI and generator for stationary-scene motion-blur test images.
- `blur_program.pyw` — Windows double-click launcher for the blur GUI.
- `requirements.txt` — runtime dependencies.
- `.gitignore` and `.editorconfig` — repository hygiene.

Downloaded SAFE products, generated outputs, virtual environments and Python caches are excluded by `.gitignore`. No local Copernicus imagery is included in the repository.

## Install

```bash
python -m pip install -r requirements.txt
```

## Run

```bash
python create_mosaic.py --tiles-dir "../../S2_Unzips" --mode visual
python tilt.py
python crop.py --center-latitude 57.049344 --center-longitude 9.922478 --width 4056 --height 3040
```

`tilt.py` and `crop.py` also accept `--off-nadir-deg`, `--look-azimuth-deg` and `--roll-deg` to override the `config.py` values for a single run. File names follow the angles actually used, so you can render several poses side by side without overwriting earlier results:

```bash
python tilt.py --off-nadir-deg 20 --look-azimuth-deg 90 --roll-deg 5
python crop.py --off-nadir-deg 20 --look-azimuth-deg 90 --roll-deg 5
```

`crop.py` must be given the same three angles as the `tilt.py` run it should crop, because they select which Stage-2 files it reads.

## Stationary-scene motion-blur test

Double-click `blur_program.pyw` to open the GUI, or run
`python tools\imageMosaicGenerator\blur_program.py` from the repository root.
Choose `full_1810` or `full_spring2025`, add one or more start tilts, and enter
azimuth, blur angle per increment, increment count and roll-slice count. The
start tilt and azimuth define the initial pose; each blur increment is an
angular rotation about that pose's rolled camera-right axis. This keeps the
blur vertical in the sensor image, while the corresponding ground direction
changes with roll. Every start-tilt/roll combination produces its own image
series. With two roll slices, the initial roll values are `0°` and `180°`;
four use `0°`, `90°`, `180°` and `270°`.

For example, start tilt `10°`, azimuth `90°`, blur increment `0.0035°`, count
`3` and two roll slices produce separate series for roll `0°` and `180°`:

- `step_00`: the unblurred reference at tilt `10°`.
- `step_01` to `step_03`: exposures with total camera rotations of `0.0035°`,
  `0.007°` and `0.0105°` about each series' sensor-vertical motion axis.

Adding another start tilt (for example `20°`) creates the same two roll series
starting from `20°`. Each start-tilt/roll combination is stored in its own
subfolder under the timestamped run folder. Its JSON sidecars retain the
entered start tilt, actual end tilt and azimuth, roll angle, roll-slice index
and slice count. The entered start tilt remains the attitude reference.

Azimuth is in `[0°,360°)`, where `0°` points north and `90°` east; it describes
the initial camera pose, since the ground look direction can change during
sensor-vertical motion. The selected georeferenced TIFF is used directly to
render an expanded sharp reference through `tilt.py`; the ORB-template image
is not used. The camera rotates at equal temporal intervals about the rolled
camera-right axis while satellite position and ground mosaic remain fixed.
Samples are spaced no more than approximately `0.0035°` apart.
Transparent/no-data samples are excluded from RGB averaging and recorded in
output alpha. Each run is saved in a timestamped folder under `test_images`,
with a PNG and JSON sidecar for each step. The GUI reports coverage and warns
if the mosaic does not cover all output pixels.

## Output file naming

The pointing parameters from `config.py` (`CAMERA_OFF_NADIR_DEG`, `CAMERA_LOOK_AZIMUTH_DEG`, `CAMERA_ROLL_DEG`) are appended to every Stage-2 and Stage-3 output file name, just before the extension, as `_nadir<N>_az<A>_roll<R>`. The paths in `config.py` (`TILT_OUTPUT_PNG`, `TILT_OUTPUT_TIFF`, `TILT_METADATA`, `CROP_OUTPUT_PNG`, `CROP_OUTPUT_TIFF`, `CROP_PREVIEW`) are *base names*; the tag is added at run time by `tag_path()` in `config.py`.

| Setting | Tag |
| --- | --- |
| nadir 5, azimuth 0, roll 0 | `nadir5_az0_roll0` |
| nadir 12.5, azimuth 135, roll -10 | `nadir12p5_az135_roll-10` |

Rules:

- Angles are in degrees, rounded to 3 decimals, trailing zeros removed.
- The decimal point is written as `p` (so file names contain only one dot, before the extension). Negative values keep their `-`.
- Example outputs for the default configuration:
  - `simulated_camera_cloudy_4056x3040_nadir5_az0_roll0.png`
  - `simulated_camera_cloudy_4056x3040_nadir5_az0_roll0.tif`
  - `simulated_camera_cloudy_metadata_nadir5_az0_roll0.json`
  - `geographic_crop_cloudy_nadir5_az0_roll0.png` / `.tif`
  - `crop_target_preview_nadir5_az0_roll0.png`
- A path passed explicitly on the command line (`--output-png`, `--output-tiff`, `--metadata`, `--preview-output`) is used exactly as given, with no tag added.
- `crop.py` finds its input files from the angles (config values or `--off-nadir-deg` etc.) and labels its outputs with the pose stored in the Stage-2 metadata, so a crop is always named after the pose it was really made from.
- The Stage-1 mosaic names are unchanged because they do not depend on camera pose.
- The metadata JSON also stores the tag as `pose_tag`, and the Stage-2 GeoTIFF now records `ROLL_DEG` alongside `OFF_NADIR_DEG` and `LOOK_AZIMUTH_DEG`.

## Camera configuration

Edit `config.py`:

```python
CAMERA_POSITION_MODE = "target"  # target | fixed_subpoint
CAMERA_ALTITUDE_M = 550_000.0
CAMERA_TARGET_LATITUDE = 57.049344
CAMERA_TARGET_LONGITUDE = 9.922478
CAMERA_OFF_NADIR_DEG = 5.0
CAMERA_LOOK_AZIMUTH_DEG = 0.0  # 0=north, 90=east, clockwise from north
CAMERA_ROLL_DEG = 0.0

CAMERA_SENSOR_WIDTH_PX = 4056
CAMERA_SENSOR_HEIGHT_PX = 3040
CAMERA_SENSOR_PIXEL_PITCH_UM = 1.55
CAMERA_FOCAL_LENGTH_MM = 25.0
```

Changing any of the three angles changes the output file names; see *Output file naming*.

### Target positioning mode

`CAMERA_POSITION_MODE = "target"` means the optical axis intersects the configured target coordinate at the requested off-nadir angle and look azimuth. The software solves the satellite's ground subpoint along the opposite geodesic bearing. For `LOOK_AZIMUTH_DEG = 0`, the camera is south of the target and looks north.

The target is assumed to lie at `CAMERA_TARGET_ELLIPSOID_HEIGHT_M` above the WGS84 ellipsoid (default 0 m). The requested off-nadir angle is the angle between the line of sight and the local ellipsoid normal at the camera ground subpoint.

### Fixed subpoint mode

Set `CAMERA_POSITION_MODE = "fixed_subpoint"` and configure `CAMERA_SUBPOINT_LATITUDE` and `CAMERA_SUBPOINT_LONGITUDE`. The camera position is fixed above that coordinate; off-nadir and azimuth define its optical axis.

## Geometry and limitations

- Earth model: WGS84 oblate ellipsoid, not a flat plane.
- Satellite: static during each exposure; no orbit, velocity, Earth rotation during exposure or attitude time history.
- Target mode solves a geometrically consistent camera subpoint for a target, altitude, off-nadir angle and look azimuth.
- Camera: ideal pinhole model with the configured IMX477 active array, focal length and pixel pitch.
- No lens distortion, optical calibration, platform boresight error, DEM, terrain parallax, buildings or terrain occlusion.
- Source Sentinel-2 L2A mosaic is already orthorectified. The output is a synthetic image formed by sampling that map product, not a reconstruction of raw sensor radiometry.
- Stage 2 PNG is RGBA; unobserved/out-of-mosaic pixels are transparent. Stage 2 GeoTIFF uses GCPs mapping camera pixels to WGS84-ellipsoid ground intersections in the mosaic CRS.

## Output and crop semantics

Stage 2 always creates the configured sensor dimensions. At 550 km, 25 mm focal length and 1.55 µm pitch, the nadir GSD is about 34.1 m/pixel; off-nadir footprint spacing changes with viewing geometry.

Stage 3 is optional. Its crop centre is defined by latitude/longitude and the target's desired fractional location in the crop (0.5,0.5 = centre). If the requested coordinate is not in the camera image, it errors instead of silently cropping another location. The default crop size equals the sensor size, so it retains the full camera frame centred on the configured target.

## Repository hygiene

- Do not commit `copernicus_tiles/`, `S2_Unzips/` or generated `output/` products.
- Do not commit virtual environments, Python caches or temporary memory-map files.
- Keep project-relative paths in `config.py`; do not add machine-specific absolute paths.
- Runtime dependencies are listed in `requirements.txt`.

## QGIS

The Stage 2 and Stage 3 GeoTIFFs are written with a grid of GCPs generated by tracing camera rays to the WGS84 ellipsoid. They are not assigned a misleading north-up affine transform. QGIS/GDAL can use the GCP-based georeferencing; for high-precision GIS use, retain the source mosaic and camera metadata as the authoritative geometry.