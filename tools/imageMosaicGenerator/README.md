# Static satellite-camera simulation (four Python scripts)

The production workflow consists of four Python scripts: `config.py`, `create_mosaic.py`, `tilt.py`, and `crop.py`.

Stage 2 renders a static pinhole camera against the WGS84 ellipsoid. The satellite is stationary during an exposure. Its position is defined by a WGS84 ground subpoint and ellipsoidal altitude; its camera attitude is defined by off-nadir angle, look azimuth and roll. This project does not propagate an orbit and does not require SatKit.

## Architecture

1. `create_mosaic.py`: discovers Sentinel-2 SAFE products, creates a georeferenced RGB mosaic GeoTIFF and matching PNG. Visual mode selects native `TCI_10m` imagery and excludes preview/quality files.
2. `tilt.py`: defines the static camera pose, intersects every sensor pixel ray with the WGS84 ellipsoid, transforms ground coordinates into the source mosaic CRS, samples the mosaic and writes a fixed 4056x3040 camera PNG/GeoTIFF plus JSON camera metadata.
3. `crop.py`: projects a requested WGS84 coordinate into the saved camera image and crops around it. If the target is outside the mosaic, camera field of view or valid source coverage, it stops with an explicit error. Cropping cannot recover unseen ground.

## Repository contents

The repository intentionally contains only the four workflow scripts plus configuration and project documentation:

- `config.py` — shared runtime settings.
- `create_mosaic.py` — full-extent Sentinel-2 mosaic and display PNG.
- `tilt.py` — static camera projection onto the WGS84 ellipsoid.
- `crop.py` — optional geographic crop of the camera image.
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

## Camera configuration

Edit `config.py`:

```python
CAMERA_POSITION_MODE = "target"  # target | fixed_subpoint
CAMERA_ALTITUDE_M = 550_000.0
CAMERA_TARGET_LATITUDE = 57.049344
CAMERA_TARGET_LONGITUDE = 9.922478
CAMERA_OFF_NADIR_DEG = 25.0
CAMERA_LOOK_AZIMUTH_DEG = 0.0  # 0=north, 90=east, clockwise from north
CAMERA_ROLL_DEG = 0.0

CAMERA_SENSOR_WIDTH_PX = 4056
CAMERA_SENSOR_HEIGHT_PX = 3040
CAMERA_SENSOR_PIXEL_PITCH_UM = 1.55
CAMERA_FOCAL_LENGTH_MM = 25.0
```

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
