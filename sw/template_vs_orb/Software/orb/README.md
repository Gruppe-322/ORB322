# ORB timing

For the shared live ORB/template-matching video, run `python live.py` from the
project root. `python orb/main.py --live` opens the same player with ORB only.
See the [project README](../README.md) for playback controls and recording.

Run from the project root:

```powershell
python orb/main.py --runs 100 --warmup 3
```

The images are loaded once and resized to **15%** (`--scale 0.15`). Each trial
uses the shared `simulation.random_rotation_frames` source, rotating the scene
by a new angle between 0 and 359 degrees around its center on the same canvas
as template matching. The default `--seed 0` makes rotations repeatable. ORB, the matcher
and the fixed template's features are prepared before timing. Warmup runs are
discarded.

Every measured trial prints its angle, validation status, overlap, position
error and detection time. It also saves an annotated PNG and a row in
`validation.csv`, including failures. By default these go in a new folder under
`orb/results/`. `--output-dir PATH` chooses a folder; `--output PATH` chooses an
additional image containing the final annotated trial (default:
`orb/orb_result.png`). Images show the expected outline in **green**, ORB's
outline in **orange**, and the validation status. A failed detection does not
stop the remaining trials.

To test specific rotations instead of random ones (`--angles` overrides `--runs`):

```powershell
python orb/main.py --angles 0 30 90 180 270 --output-dir orb/results/cardinal_check
```

## Validation

Before measuring, an independent `TM_CCOEFF_NORMED` search at original resolution
establishes the template's reference rectangle. A score below 0.9 stops setup
rather than accepting an uncertain reference. For a manually verified crop,
provide `--reference-top-left X Y` in **original scene pixels** to bypass that
search. The reference assumes the template is an unrotated crop at the scene's
original scale.

The known rotation matrix transforms the reference rectangle for each trial.
A trial passes only if ORB returns a finite, convex polygon containing the
expected center, with intersection-over-union (IoU) at least 0.5. Configure that
threshold with `--min-iou`. Inlier count alone is not validation: a distorted or
oversized polygon can contain the expected point and still fail the overlap
check. Center and corner errors are recorded in scaled pixels; corner errors
are approximate to a pixel because the scene and template are resized separately.

CSV statuses are `PASS`, `WRONG_LOCATION`, `NOT_FOUND` and `OUT_OF_FRAME`. The last
status identifies targets not fully visible after rotation. The summary reports
the success rate over all trials. Exit code 0 means every trial passed, 1 means
at least one did not, and 2 indicates a setup or file error. All trial outputs
are saved before returning validation exit code 1.

For templates smaller than 64 pixels on either side, ORB uses `patchSize=15`
and `edgeThreshold=5`. This allows features in the default 71 x 48 scaled crop;
the usual 31-pixel border would exclude them all. Larger templates retain
OpenCV's default patch and border settings. The active settings are printed.
Use `--scale 1` to run at original resolution.

Two timings are printed using `perf_counter()`:

- **ORB features**: scene keypoint detection and descriptor computation
  (`detectAndCompute`).
- **Full detection**: scene features, Hamming descriptor matching, ratio filtering,
  RANSAC homography and corner projection. Use this to compare localization speed.

Both exclude image loading, resizing, rotation, reference matching, validation,
template preparation, drawing, PNG/CSV writing and console output. The means
include all detection attempts, including failures. Times describe detection
with a fixed template and a scene already in memory. They exclude camera
acquisition and startup cost.
The reusable algorithm is `ORBDetector(template).detect(scene)`; both inputs are
grayscale NumPy images. Reuse the detector across scenes.

## Comparison with template matching

`templateMatching/main.py` times the search across all 72 rotated templates,
including `matchTemplate`, `minMaxLoc` and best-result selection, for each method.
It excludes loading, resizing, rotation, visualization and CSV writing. Compare
one method's `elapsed_seconds` with ORB's **Full detection** mean/median in seconds.
Feature extraction alone does not locate the template.

The current runs use different workloads:

| | ORB defaults | Template matching defaults |
|---|---|---|
| Scene | 1229 x 828 (`--scale 0.15`) | 573 x 386 (`size = 0.07`) |
| Template | `orb/egeholm.png`, 71 x 48 after resizing | selected crop, 21 x 21 after resizing |
| Rotation | new seeded random scene rotation each trial | new random scene rotation each trial |

For a direct comparison, use the same source scene, template crop, image scale
and scene rotations in both methods, with template preparation outside both
timers. Use the same number of trials, warmups and OpenCV thread settings. Check
that both methods still find the target; speed alone does not measure accuracy.
ORB accepts `--scene`, `--template` and `--scale` to control its inputs. Match
the scene scale and template crops for a direct batch comparison. Both programs
now use the same seeded generator, so matching source, scale and seed produces
the same trial angles and images. The shared live player also uses one target
region and scale for both detectors. Very small or untextured templates may
produce too few ORB features; increase `--scale` if necessary.

Run the reference, geometry, real ORB, per-trial output and timing-isolation tests:

```powershell
python -m unittest orb.test_main
```
