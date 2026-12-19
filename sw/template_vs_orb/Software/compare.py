"""Paired, isolated ORB/template benchmark with CSV and a Danish report."""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import platform
import sys
from time import perf_counter

import cv2 as cv
import numpy as np

from live import prepare_detectors
from orb.main import DEFAULT_SCALE, DEFAULT_SCENE, DEFAULT_TEMPLATE, validate_detection
from simulation import random_rotation_frames, transform_corners
from templateMatching.main import DEFAULT_METHOD, SUPPORTED_METHODS


PROJECT_DIR = Path(__file__).resolve().parent
TRIAL_FIELDS = [
    'run', 'angle_degrees', 'detector', 'status', 'elapsed_seconds',
    'polygon_iou', 'center_error_pixels', 'detected_angle_degrees',
    'angle_error_degrees', 'pose_pass', 'error',
]


def angle_error_degrees(actual, expected):
    """Absolute circular error, including wraparound at 0/360 degrees."""
    return abs((actual - expected + 180) % 360 - 180)


def detected_angle_degrees(name, detection):
    if detection is None:
        return None
    if name == 'Template':
        angle = float(detection.angle_degrees)
    else:
        corners = np.asarray(detection.corners, dtype=float).reshape(4, 2)
        edge = corners[1] - corners[0]
        if not np.isfinite(edge).all() or np.linalg.norm(edge) < 1e-9:
            return None
        # OpenCV positive scene rotation turns a horizontal edge upwards.
        angle = -math.degrees(math.atan2(edge[1], edge[0]))
    return angle % 360 if math.isfinite(angle) else None


def measure_detection(
    name, detector, frame, reference, min_iou=0.5,
    max_center_error=5.0, max_angle_error=5.0, rng_seed=0,
):
    expected = transform_corners(reference, frame.matrix)
    cv.setRNGSeed(rng_seed)
    detection, failure = None, ''
    started = perf_counter()
    try:
        detection = detector.detect(frame.image)
    except (RuntimeError, ValueError, cv.error) as error:
        failure = str(error)
    elapsed = perf_counter() - started
    validation = validate_detection(detection, expected, frame.image.shape, min_iou)
    angle = detected_angle_degrees(name, detection)
    angle_error = angle_error_degrees(angle, frame.angle_degrees) if angle is not None else None
    pose_pass = (
        validation.status == 'PASS'
        and validation.center_error_pixels <= max_center_error
        and angle_error is not None and angle_error <= max_angle_error
    )
    return {
        'run': frame.index,
        'angle_degrees': frame.angle_degrees,
        'detector': name,
        'status': validation.status,
        'elapsed_seconds': elapsed,
        'polygon_iou': validation.iou,
        'center_error_pixels': validation.center_error_pixels,
        'detected_angle_degrees': angle,
        'angle_error_degrees': angle_error,
        'pose_pass': pose_pass,
        'error': failure or validation.reason,
    }


def summarize(rows):
    """Count every attempt; quality errors describe successful localizations."""
    summaries = []
    for name in dict.fromkeys(row['detector'] for row in rows):
        attempts = [row for row in rows if row['detector'] == name]
        visible = [row for row in attempts if row['status'] != 'OUT_OF_FRAME']
        passed = [row for row in attempts if row['status'] == 'PASS']
        errors = [row for row in passed if all(
            row[key] is not None and math.isfinite(row[key])
            for key in ('center_error_pixels', 'angle_error_degrees')
        )]
        times = [row['elapsed_seconds'] * 1000 for row in attempts]
        pose_passes = sum(row['pose_pass'] for row in attempts)
        summary = {
            'detector': name,
            'trials': len(attempts),
            'visible_trials': len(visible),
            'passes': len(passed),
            'success_rate_percent': 100 * len(passed) / len(attempts),
            'visible_success_rate_percent': 100 * len(passed) / len(visible) if visible else None,
            'pose_passes': pose_passes,
            'pose_success_rate_percent': 100 * pose_passes / len(visible) if visible else None,
            'out_of_frame': len(attempts) - len(visible),
            'not_found': sum(row['status'] == 'NOT_FOUND' for row in attempts),
            'wrong_location': sum(row['status'] == 'WRONG_LOCATION' for row in attempts),
            'mean_detection_ms': float(np.mean(times)),
            'median_detection_ms': float(np.median(times)),
            'p95_detection_ms': float(np.percentile(times, 95)),
            'detection_hz': 1000 / float(np.mean(times)) if np.mean(times) > 0 else None,
            'mean_iou_visible': float(np.mean([row['polygon_iou'] for row in visible])) if visible else None,
            'error_samples': len(errors),
        }
        for source, suffix in [('center_error_pixels', 'center_error_px'), ('angle_error_degrees', 'angle_error_deg')]:
            values = [row[source] for row in errors]
            summary[f'mean_{suffix}'] = float(np.mean(values)) if values else None
            summary[f'median_{suffix}'] = float(np.median(values)) if values else None
            summary[f'p95_{suffix}'] = float(np.percentile(values, 95)) if values else None
        summaries.append(summary)
    return summaries


def write_csv(path, rows, fields):
    # A BOM makes UTF-8 detection reliable when opening these CSVs in Excel.
    with path.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def save_plot(path, rows, summaries):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    colors = {'ORB': '#3478b8', 'Template': '#dd8730'}
    figure, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    for summary in summaries:
        name = summary['detector']
        selected = sorted((row for row in rows if row['detector'] == name), key=lambda row: row['angle_degrees'])
        visible = [row for row in selected if row['status'] != 'OUT_OF_FRAME']
        passed = [row for row in visible if row['status'] == 'PASS']
        color = colors[name]
        axes[0, 0].bar(name, summary['visible_success_rate_percent'] or 0, color=color)
        axes[0, 1].bar(name, summary['mean_detection_ms'], color=color)
        axes[0, 1].text(name, summary['mean_detection_ms'] * 1.1,
                        f"{summary['mean_detection_ms']:.1f} ms", ha='center')
        axes[1, 0].scatter([row['angle_degrees'] for row in visible],
                           [row['polygon_iou'] for row in visible], s=14, alpha=0.75, label=name, color=color)
        axes[1, 1].scatter([row['angle_degrees'] for row in passed],
                           [row['angle_error_degrees'] for row in passed], s=14, alpha=0.75, label=name, color=color)
    axes[0, 0].set(title='Korrekt lokalisering (synlige targets)', ylabel='Succes (%)', ylim=(0, 105))
    axes[0, 1].set(title='Detektionstid, gennemsnit (alle forsøg)', ylabel='Millisekunder, logskala', yscale='log')
    axes[0, 1].margins(y=0.25)
    axes[1, 0].set(title='Overlap med kendt målregion', xlabel='Scenens rotation (grader)', ylabel='IoU', ylim=(0, 1.05))
    axes[1, 1].set(title='Vinkelfejl ved korrekt lokalisering', xlabel='Scenens rotation (grader)', ylabel='Absolut fejl (grader)')
    for axis in axes.flat:
        axis.grid(axis='y', alpha=0.2)
        axis.set_axisbelow(True)
    axes[1, 0].legend()
    axes[1, 1].legend()
    figure.suptitle(f"Template matching vs ORB · {summaries[0]['trials']} identiske rotationer", fontsize=15)
    figure.savefig(path, dpi=170)
    plt.close(figure)


def write_report(path, metadata, summaries):
    by_name = {item['detector']: item for item in summaries}
    orb, template = by_name['ORB'], by_name['Template']

    def fmt(value, digits=2):
        return '—' if value is None else f'{value:.{digits}f}'.replace('.', ',')

    metrics = [
        ('Forsøg', 'trials', 0), ('Fuldt synlige targets', 'visible_trials', 0),
        ('Korrekt lokalisering, alle forsøg (%)', 'success_rate_percent', 1),
        ('Korrekt lokalisering, synlige targets (%)', 'visible_success_rate_percent', 1),
        ('Position + vinkel inden for tolerancer, synlige targets (%)', 'pose_success_rate_percent', 1),
        ('Gns. overlap / IoU, synlige targets', 'mean_iou_visible', 3),
        ('Gns. centrumfejl ved korrekt lokalisering (px)', 'mean_center_error_px', 2),
        ('P95 centrumfejl ved korrekt lokalisering (px)', 'p95_center_error_px', 2),
        ('Gns. vinkelfejl ved korrekt lokalisering (grader)', 'mean_angle_error_deg', 2),
        ('P95 vinkelfejl ved korrekt lokalisering (grader)', 'p95_angle_error_deg', 2),
        ('Antal observationer for fejlmål', 'error_samples', 0),
        ('Gns. detektionstid, alle forsøg (ms)', 'mean_detection_ms', 2),
        ('Median detektionstid, alle forsøg (ms)', 'median_detection_ms', 2),
        ('P95 detektionstid, alle forsøg (ms)', 'p95_detection_ms', 2),
        ('Detektioner/s ud fra gennemsnitstid', 'detection_hz', 2),
        ('Ikke fundet', 'not_found', 0), ('Forkert lokalisering', 'wrong_location', 0),
        ('Target uden for billedet', 'out_of_frame', 0),
    ]
    speedup = template['mean_detection_ms'] / orb['mean_detection_ms']
    lines = [
        '# Template matching vs ORB', '',
        f"Kørt {metadata['created_at_utc']} på {orb['trials']} identiske rotationer af samme scene og målområde.", '',
        f"ORB's gennemsnitlige detektionstid var **{fmt(speedup, 1)} gange lavere** end template matching.", '',
        '| Måling | Template matching | ORB |', '|---|---:|---:|',
    ]
    lines.extend(f'| {label} | {fmt(template[key], digits)} | {fmt(orb[key], digits)} |' for label, key, digits in metrics)
    lines.extend([
        '', '![Sammenligning](comparison.png)', '',
        '## Målemetode', '',
        f"- Fælles scene: `{metadata['scene']['path']}`; template: `{metadata['template']['path']}`.",
        f"- Skala: {metadata['scale']}; scene: {metadata['scene_size_wh']} px; template: {metadata['template_size_wh']} px.",
        f"- Template-metode: `{metadata['method']}`, {metadata['rotation_bank_size']} forberedte rotationer med 5 graders mellemrum.",
        f"- Seed: {metadata['seed']}; {metadata['warmup']} opvarmningsforsøg pr. metode, som ikke indgår i resultaterne.",
        f"- OpenCV {metadata['opencv_version']}; {metadata['opencv_threads']} OpenCV-tråd(e). Metoderne kører sekventielt, og rækkefølgen skifter for hvert billede.",
        f"- Korrekt lokalisering kræver en gyldig konveks polygon, der indeholder det kendte centrum, og IoU ≥ {metadata['min_iou']}.",
        f"- Position + vinkel kræver desuden centrumfejl ≤ {metadata['max_center_error_px']} skalerede pixels og cirkulær vinkelfejl ≤ {metadata['max_angle_error_deg']} grader.",
        '- Centrum- og vinkelfejl beregnes kun for korrekt lokaliserede targets. Mislykkede forsøg tæller med i succesrate og køretid; manglende detektion har IoU 0.',
        '- IoU og rater for synlige targets udelader OUT_OF_FRAME. Den samlede succesrate medregner disse som ikke beståede.',
        '- P95 er 95-percentilen. Detektioner/s er 1 divideret med gennemsnitlig detektionstid og omfatter kun detektoren.',
        '- Tid omfatter hele detect-kaldet. Indlæsning, skalering, billedrotation, template-forberedelse, validering og eksport ligger uden for målingen.',
        '- ORB-vinkel udledes fra første kant i det fundne polygon; template-vinkel er den valgte rotationsbanks vinkel.', '',
        '## Afgrænsning', '',
        'Dette er en rotationstest på én kendt scene. Den måler ikke robusthed over for nye scener, lysændringer, støj, perspektiv eller ændret højde. '
        'Template-banken bruger også omgivende pixels fra originalscenen; ORB bruger den faste template. Resultaterne gælder de eksisterende implementeringer og dette datasæt.', '',
        'Template matching returnerer et akseparallelt crop-rektangel, mens ORB returnerer det transformerede template-polygon. '
        'IoU påvirkes derfor også af forskellig regiongeometri. Centrum- og vinkelfejl supplerer overlapmålet; hjørnefejl sammenlignes ikke direkte. '
        'Fejlmål for succesfulde forsøg skal læses sammen med succesraten.', '',
        'Køretider gælder denne computer og OpenCV-konfiguration. De er ikke målinger af ZedBoard eller en fuld kamerapipeline. '
        'Ét gennemløb giver ikke et usikkerhedsinterval for køretiden.', '',
        '## Filer', '',
        '- `summary.csv`: én række pr. metode, egnet til regneark.',
        '- `trials.csv`: én række pr. metode og billede, inklusive fejl.',
        '- `results.json`: resultater og konfiguration, versionsnumre samt SHA-256 af input og benchmarkkode.',
        '- `comparison.png`: figur til rapport eller præsentation.', '',
        'Genkørsel med samme indstillinger fra projektroden:', '', '```powershell',
        metadata['reproduce_command'], '```', '',
    ])
    path.write_text('\n'.join(lines), encoding='utf-8')


def file_record(path):
    path = Path(path).resolve()
    try:
        name = path.relative_to(PROJECT_DIR).as_posix()
    except ValueError:
        name = str(path)
    return {'path': name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def run_benchmark(args):
    args.detector = 'both'
    previous_threads = cv.getNumThreads()
    cv.setNumThreads(args.threads)
    try:
        scene, reference, score, detectors = prepare_detectors(args)
        output_dir = args.output_dir
        output_dir.mkdir(parents=True, exist_ok=False)
        for frame in random_rotation_frames(scene, count=max(1, args.warmup), seed=args.seed + 1):
            if frame.index > args.warmup:
                break
            for name, detector in detectors.items():
                measure_detection(name, detector, frame, reference, args.min_iou,
                                  args.max_center_error, args.max_angle_error, args.seed)
        rows = []
        for frame in random_rotation_frames(scene, count=args.runs, seed=args.seed, angles=args.angles):
            items = list(detectors.items())
            if frame.index % 2 == 0:
                items.reverse()
            for name, detector in items:
                rows.append(measure_detection(name, detector, frame, reference, args.min_iou,
                                              args.max_center_error, args.max_angle_error, args.seed))
            if frame.index % 10 == 0 or frame.index == 1:
                print(f'Processed {frame.index} paired frames', flush=True)
        summaries = summarize(rows)
        original_template = cv.imread(str(args.template), cv.IMREAD_GRAYSCALE)
        height, width = original_template.shape
        scaled_template = cv.resize(original_template, None, fx=args.scale, fy=args.scale)
        command = (
            f'python compare.py --runs {args.runs} --warmup {args.warmup} --seed {args.seed} '
            f'--scale {args.scale} --threads {args.threads} --method {args.method} '
            f'--min-iou {args.min_iou} --max-center-error {args.max_center_error} '
            f'--max-angle-error {args.max_angle_error}'
        )
        # PowerShell single-quoted arguments preserve spaces and literal characters.
        for flag, path in [('--scene', args.scene), ('--template', args.template)]:
            command += f" {flag} '" + file_record(path)['path'].replace("'", "''") + "'"
        if args.reference_top_left:
            command += ' --reference-top-left ' + ' '.join(map(str, args.reference_top_left))
        if args.angles:
            command += ' --angles ' + ' '.join(map(str, args.angles))
        metadata = {
            'created_at_utc': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'scene': file_record(args.scene), 'template': file_record(args.template),
            'scene_size_wh': [scene.shape[1], scene.shape[0]],
            'template_size_wh': [scaled_template.shape[1], scaled_template.shape[0]],
            'original_template_size_wh': [width, height],
            'scale': args.scale, 'seed': args.seed, 'warmup': args.warmup,
            'requested_runs': args.runs, 'angles': args.angles,
            'method': args.method, 'rotation_bank_size': len(detectors['Template'].rotated_templates),
            'min_iou': args.min_iou, 'max_center_error_px': args.max_center_error,
            'max_angle_error_deg': args.max_angle_error,
            'reference_score': score, 'reference_top_left': args.reference_top_left,
            'opencv_version': cv.__version__, 'opencv_threads': cv.getNumThreads(),
            'python_version': platform.python_version(), 'numpy_version': np.__version__,
            'platform': platform.platform(), 'processor': platform.processor(),
            'code': [file_record(PROJECT_DIR / path) for path in (
                'compare.py', 'live.py', 'simulation.py', 'orb/main.py', 'templateMatching/main.py')],
            'reproduce_command': command,
        }
        rows.sort(key=lambda row: (row['run'], row['detector']))
        write_csv(output_dir / 'trials.csv', rows, TRIAL_FIELDS)
        write_csv(output_dir / 'summary.csv', summaries, list(summaries[0]))
        (output_dir / 'results.json').write_text(json.dumps(
            {'metadata': metadata, 'summary': summaries, 'trials': rows},
            indent=2, ensure_ascii=False, allow_nan=False,
        ) + '\n', encoding='utf-8')
        save_plot(output_dir / 'comparison.png', rows, summaries)
        write_report(output_dir / 'report.md', metadata, summaries)
        for item in summaries:
            print(f"{item['detector']}: {item['passes']}/{item['trials']} PASS, "
                  f"{item['mean_detection_ms']:.2f} ms, mean angle error {item['mean_angle_error_deg']} deg")
        print(f'Report: {output_dir / "report.md"}')
        return 0
    finally:
        cv.setNumThreads(previous_threads)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, default=DEFAULT_SCENE)
    parser.add_argument('--template', type=Path, default=DEFAULT_TEMPLATE)
    parser.add_argument('--scale', type=float, default=DEFAULT_SCALE)
    parser.add_argument('--runs', type=int, default=100)
    parser.add_argument('--warmup', type=int, default=3)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--threads', type=int, default=1)
    parser.add_argument('--method', choices=SUPPORTED_METHODS, default=DEFAULT_METHOD)
    parser.add_argument('--angles', type=float, nargs='+')
    parser.add_argument('--reference-top-left', type=float, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('--min-iou', type=float, default=0.5)
    parser.add_argument('--max-center-error', type=float, default=5)
    parser.add_argument('--max-angle-error', type=float, default=5)
    parser.add_argument('--output-dir', type=Path,
                        default=PROJECT_DIR / 'comparison_results' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    args = parser.parse_args(argv)
    if args.runs < 1 or args.warmup < 0 or args.threads < 1:
        parser.error('--runs and --threads must be positive; --warmup must be non-negative')
    if not 0 <= args.seed < 2**31:
        parser.error('--seed must be between 0 and 2147483647')
    if not math.isfinite(args.scale) or args.scale <= 0:
        parser.error('--scale must be finite and positive')
    if not math.isfinite(args.min_iou) or not 0 < args.min_iou <= 1:
        parser.error('--min-iou must be between 0 (exclusive) and 1')
    if any(not math.isfinite(value) or value < 0 for value in (args.max_center_error, args.max_angle_error)):
        parser.error('error tolerances must be finite and non-negative')
    if args.angles is not None and not np.isfinite(args.angles).all():
        parser.error('--angles must be finite')
    try:
        return run_benchmark(args)
    except (OSError, RuntimeError, ValueError, cv.error) as error:
        parser.error(str(error))


if __name__ == '__main__':
    sys.exit(main())
