# Template matching vs ORB

[Read the original report in Danish](template_vs_orb_100/report.md) · [View the plot](template_vs_orb_100/comparison.png) · [Download the measurements](template_vs_orb_100/trials.csv)

The benchmark tests both detectors on the same 100 rotations of one scene.
These are PC detection times from 6 November 2026. Setup, rendering and
image rotation are excluded. ZedBoard performance was not measured.

| Detector | Correct locations | Within 5 px and 5° | Mean detection time |
| --- | ---: | ---: | ---: |
| Template matching | 100/100 | 100/100 | 537.30 ms |
| ORB | 97/100 | 88/100 | 16.92 ms |

The [summary](template_vs_orb_100/summary.csv) and [run metadata](template_vs_orb_100/results.json)
include the original parameters and results. The metadata records the SHA-256
hashes of the five Python source files and two images used in that run.

## Run from the ORB322 checkout

Use Python 3.12, NumPy, OpenCV and Matplotlib. The input images are included in
`Software/orb/`. Git LFS supplies the PNGs when cloning the repository.
The Python scripts need no compilation or board connection.

In PowerShell, start at the repository root and set up the environment once.

```powershell
cd sw\template_vs_orb\Software
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

From that same directory, run the benchmark with the original settings.

```powershell
.\.venv\Scripts\python.exe compare.py --runs 100 --warmup 3 --seed 0 --scale 0.15 --threads 1
```

Each run writes a report, plot, CSVs and JSON to a new directory under
`Software/comparison_results/`. The original files stay in `template_vs_orb_100/`.

## Live view and tests

Run either command from `sw/template_vs_orb/Software`. Press Q to close the live view.

```powershell
.\.venv\Scripts\python.exe live.py
.\.venv\Scripts\python.exe -m unittest test_simulation test_live test_compare orb.test_main templateMatching.test_main
```

See the [software guide](Software/README.md) for recording options and individual detector commands.
