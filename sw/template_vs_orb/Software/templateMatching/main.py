import cv2 as cv
import numpy as np
import csv
import argparse
import statistics
import json
from dataclasses import dataclass
from matplotlib import pyplot as plt
from pathlib import Path
import sys
import time
from datetime import datetime

size = 0.07
SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from simulation import random_rotation_frames

COMPARISON_CSV = SCRIPT_DIR / 'method_comparison.csv'
STATISTICS_CSV = SCRIPT_DIR / 'method_statistics.csv'
PIXEL_VALIDATION_CSV = SCRIPT_DIR / 'pixel_validation.csv'
PIXEL_STATISTICS_CSV = SCRIPT_DIR / 'pixel_statistics.csv'
TEMPLATE_DIR = SCRIPT_DIR / 'selected_templates'
TEMPLATE_CENTER_FILE = SCRIPT_DIR / 'selected_template_center.json'
DEFAULT_METHOD = 'TM_SQDIFF'
SUPPORTED_METHODS = (
    'TM_CCOEFF',
    'TM_CCOEFF_NORMED',
    'TM_CCORR',
    'TM_CCORR_NORMED',
    'TM_SQDIFF',
    'TM_SQDIFF_NORMED',
)
COMPARISON_FIELDS = [
    'timestamp', 'method', 'template', 'matched_angle', 'reference_angle',
    'angle_difference_degrees', 'position_difference_pixels', 'score',
    'top_left_x', 'top_left_y', 'elapsed_seconds', 'reference_accepted',
    'validation_status', 'feedback',
]
PIXEL_VALIDATION_FIELDS = [
    'timestamp', 'method', 'target_x', 'target_y', 'template', 'matched_angle',
    'top_left_x', 'top_left_y', 'box_width', 'box_height',
    'contains_target_pixel', 'target_box_distance_pixels', 'elapsed_seconds',
]


@dataclass
class TemplateDetection:
    corners: np.ndarray
    template_name: str
    angle_degrees: float
    score: float
    response: np.ndarray


class TemplateMatcher:
    """Search an already prepared rotation bank; detection performs no I/O."""

    def __init__(self, rotated_templates, method_name=DEFAULT_METHOD):
        if method_name not in SUPPORTED_METHODS:
            raise ValueError(f'Unknown template matching method: {method_name}')
        self.rotated_templates = list(rotated_templates)
        if not self.rotated_templates:
            raise ValueError('No rotated templates were provided.')
        for name, angle, image in self.rotated_templates:
            if not isinstance(image, np.ndarray) or image.ndim != 2 or image.size == 0:
                raise ValueError(f'Template {name} must be a nonempty grayscale image.')
            if not np.isfinite(angle):
                raise ValueError(f'Template {name} has a nonfinite angle.')
        self.method_name = method_name
        self.method = getattr(cv, method_name)

    @classmethod
    def from_scene(
        cls, scene, center, crop_size, scale=1.0, angle_step=5,
        method_name=DEFAULT_METHOD,
    ):
        """Prepare contextual rotated crops from the original source, once."""
        if not isinstance(scene, np.ndarray) or scene.ndim != 2 or scene.size == 0:
            raise ValueError('The source must be a nonempty grayscale scene.')
        if len(crop_size) != 2 or any(not isinstance(value, (int, np.integer)) or value <= 0 for value in crop_size):
            raise ValueError('crop_size must contain positive integer width and height.')
        if len(center) != 2 or not np.isfinite(center).all():
            raise ValueError('The crop center must contain two finite coordinates.')
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError('Template scale must be finite and positive.')
        if not np.isfinite(angle_step) or not 0 < angle_step <= 360:
            raise ValueError('angle_step must be between 0 (exclusive) and 360.')
        width, height = crop_size
        if round(width * scale) < 1 or round(height * scale) < 1:
            raise ValueError('The scaled template must be at least one pixel wide and high.')
        center = tuple(float(value) for value in center)
        bank = []
        for angle in np.arange(0, 360, angle_step):
            matrix = cv.getRotationMatrix2D(center, float(angle), 1.0)
            matrix[0, 2] += width // 2 - center[0]
            matrix[1, 2] += height // 2 - center[1]
            crop = cv.warpAffine(scene, matrix, (width, height))
            if scale != 1.0:
                crop = cv.resize(crop, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
            bank.append((f'{angle:g}.png', float(angle), crop))
        return cls(bank, method_name)

    def detect(self, scene):
        if not isinstance(scene, np.ndarray) or scene.ndim != 2 or scene.size == 0:
            raise ValueError('The scene must be a nonempty grayscale image.')
        best = None
        use_min = self.method in (cv.TM_SQDIFF, cv.TM_SQDIFF_NORMED)
        for name, angle, template in self.rotated_templates:
            height, width = template.shape[:2]
            if height > scene.shape[0] or width > scene.shape[1]:
                raise ValueError(f'Template {name} is larger than the scene.')
            if template.dtype != scene.dtype:
                raise ValueError(f'Template {name} and scene must have the same pixel type.')
            response = cv.matchTemplate(scene, template, self.method)
            minimum, maximum, minimum_location, maximum_location = cv.minMaxLoc(response)
            score = minimum if use_min else maximum
            if best is None or (score < best.score if use_min else score > best.score):
                x, y = minimum_location if use_min else maximum_location
                corners = np.float32([
                    [x, y], [x + width - 1, y],
                    [x + width - 1, y + height - 1], [x, y + height - 1],
                ]).reshape(4, 1, 2)
                best = TemplateDetection(corners, name, float(angle), float(score), response.copy())
        return best


def load_scene(scale=size, scene_path=None):
    path = Path(scene_path) if scene_path is not None else SCRIPT_DIR / 'denmark.png'
    scene = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    if scene is None:
        raise FileNotFoundError(f'Could not read {path}')
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('Scene scale must be finite and positive.')
    if round(scene.shape[1] * scale) < 1 or round(scene.shape[0] * scale) < 1:
        raise ValueError('The scaled scene must be at least one pixel wide and high.')
    if scale != 1:
        scene = cv.resize(scene, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    return scene


def load_rotated_templates(scale=size, template_dir=None):
    folder = Path(template_dir) if template_dir is not None else TEMPLATE_DIR
    paths = sorted(folder.glob('*.png'), key=lambda path: float(path.stem.split('-', 1)[0]))
    if not paths:
        raise FileNotFoundError(f'No rotated templates found in {folder}')
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('Template scale must be finite and positive.')
    bank = []
    for path in paths:
        angle = float(path.stem.split('-', 1)[0])
        template = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
        if template is None:
            raise FileNotFoundError(f'Could not read {path}')
        if round(template.shape[1] * scale) < 1 or round(template.shape[0] * scale) < 1:
            raise ValueError(f'The scaled template is smaller than one pixel: {path}')
        if scale != 1:
            template = cv.resize(template, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
        bank.append((path.name, angle, template))
    return bank

def create_rotated_templates(image_path=None, output_dir=None, crop_size=300):
    """Click a template center and save crops rotated every five degrees."""
    image_path = Path(image_path) if image_path is not None else SCRIPT_DIR / 'denmark.png'
    output_dir = Path(output_dir) if output_dir is not None else SCRIPT_DIR / 'rotatedTemplate'
    if not isinstance(crop_size, int) or crop_size <= 0:
        raise ValueError('crop_size must be a positive integer')

    image = cv.imread(str(image_path), cv.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f'Could not read {image_path}')

    height, width = image.shape[:2]
    scale = min(1.0, 1200 / width, 800 / height)
    preview = cv.resize(image, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    preview_height, preview_width = preview.shape[:2]

    figure, axis = plt.subplots()
    axis.imshow(preview, cmap='gray')
    axis.set_title(f'Click the template center ({crop_size} x {crop_size} original pixels)')
    axis.axis('off')
    points = plt.ginput(1, timeout=0, mouse_stop=3)
    plt.close(figure)
    if not points:
        return None

    x, y = points[0]
    center = (x * width / preview_width, y * height / preview_height)
    output_dir.mkdir(parents=True, exist_ok=True)
    angles = range(0, 360, 5)

    for angle in angles:
        matrix = cv.getRotationMatrix2D(center, angle, 1.0)
        matrix[0, 2] += crop_size // 2 - center[0]
        matrix[1, 2] += crop_size // 2 - center[1]
        cropped = cv.warpAffine(image, matrix, (crop_size, crop_size))
        destination = output_dir / f'{angle}.png'
        if not cv.imwrite(str(destination), cropped):
            raise OSError(f'Could not write {destination}')

    print(f'Saved {len(angles)} rotated templates to {output_dir}, centered at {center}')
    return center


def TemplateMatching(
    template_center, show_result=False, frame=None, rotated_templates=None,
    scale=size, method_name=DEFAULT_METHOD,
):
    if frame is None:
        scene = load_scene(scale)
        frame = next(random_rotation_frames(scene, count=1, seed=0))
    img2 = frame.image
    print('deg is:', frame.angle_degrees)
    source_center = np.array([template_center[0] * scale, template_center[1] * scale, 1.0])
    transformed_center = frame.matrix @ source_center
    target_point = (round(transformed_center[0]), round(transformed_center[1]))

    if rotated_templates is None:
        rotated_templates = load_rotated_templates(scale)

    timestamp = datetime.now().isoformat(timespec='seconds')
    matcher = TemplateMatcher(rotated_templates, method_name)
    method_start = time.perf_counter()
    detection = matcher.detect(img2)
    elapsed = time.perf_counter() - method_start
    best_score = detection.score
    best_res = detection.response
    best_angle = detection.angle_degrees
    best_template = detection.template_name
    top_left = tuple(np.rint(detection.corners[0, 0]).astype(int))
    w = round(float(detection.corners[1, 0, 0] - detection.corners[0, 0, 0])) + 1
    h = round(float(detection.corners[3, 0, 1] - detection.corners[0, 0, 1])) + 1
    print(
        f'{method_name}: {best_template}, angle: {best_angle}, '
        f'top-left: {top_left}, score: {best_score}'
    )

    display_img = img2.copy()
    bottom_right = (top_left[0] + w, top_left[1] + h)
    cv.rectangle(display_img, top_left, bottom_right, 255, 2)
    gray_res = cv.normalize(best_res, None, 0, 255, cv.NORM_MINMAX)
    cv.imwrite('matchResult.png', gray_res.astype('uint8'))
    cv.imwrite('match.png', display_img)

    if show_result:
        figure, axes = plt.subplots(1, 2)
        axes[0].imshow(best_res, cmap='gray')
        axes[0].set_title('Matching Result')
        axes[0].set_xticks([])
        axes[0].set_yticks([])
        axes[1].imshow(display_img, cmap='gray')
        axes[1].set_title('Detected Point')
        axes[1].set_xticks([])
        axes[1].set_yticks([])
        figure.suptitle(method_name)
        plt.show()
        plt.close(figure)

    write_header = not COMPARISON_CSV.exists() or COMPARISON_CSV.stat().st_size == 0
    with COMPARISON_CSV.open('a', newline='', encoding='utf-8') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=COMPARISON_FIELDS)
        if write_header:
            writer.writeheader()
        # Preserve the existing CSV layout for historical method-comparison data.
        writer.writerow({
            'timestamp': timestamp,
            'method': method_name,
            'template': best_template,
            'matched_angle': best_angle,
            'reference_angle': best_angle,
            'angle_difference_degrees': '',
            'position_difference_pixels': 0,
            'score': best_score,
            'top_left_x': top_left[0],
            'top_left_y': top_left[1],
            'elapsed_seconds': elapsed,
            'reference_accepted': '',
            'validation_status': 'REFERENCE',
            'feedback': '',
        })

    target_x, target_y = target_point
    distance_x = max(top_left[0] - target_x, 0, target_x - (top_left[0] + w - 1))
    distance_y = max(top_left[1] - target_y, 0, target_y - (top_left[1] + h - 1))
    contains_target = distance_x == 0 and distance_y == 0
    target_box_distance = float(np.hypot(distance_x, distance_y))

    write_header = not PIXEL_VALIDATION_CSV.exists() or PIXEL_VALIDATION_CSV.stat().st_size == 0
    with PIXEL_VALIDATION_CSV.open('a', newline='', encoding='utf-8') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=PIXEL_VALIDATION_FIELDS)
        if write_header:
            writer.writeheader()
        writer.writerow({
            'timestamp': timestamp,
            'method': method_name,
            'target_x': target_x,
            'target_y': target_y,
            'template': best_template,
            'matched_angle': best_angle,
            'top_left_x': top_left[0],
            'top_left_y': top_left[1],
            'box_width': w,
            'box_height': h,
            'contains_target_pixel': contains_target,
            'target_box_distance_pixels': target_box_distance,
            'elapsed_seconds': elapsed,
        })


def get_template_center(force_selection=False):
    if not force_selection and TEMPLATE_CENTER_FILE.exists():
        with TEMPLATE_CENTER_FILE.open(encoding='utf-8') as center_file:
            saved_center = json.load(center_file)
        if any(TEMPLATE_DIR.glob('*.png')):
            return (float(saved_center['x']), float(saved_center['y']))

    center = create_rotated_templates(output_dir=TEMPLATE_DIR)
    if center is None:
        print('Template selection cancelled; no matching was performed.')
        return None

    with TEMPLATE_CENTER_FILE.open('w', encoding='utf-8') as center_file:
        json.dump({'x': center[0], 'y': center[1]}, center_file)
    return center


def write_statistics_csv(path, fields, rows):
    output_path = path
    try:
        with output_path.open('w', newline='', encoding='utf-8') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
    except PermissionError:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        output_path = path.with_name(f'{path.stem}_{timestamp}{path.suffix}')
        with output_path.open('w', newline='', encoding='utf-8') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        print(f'{path.name} is unavailable; statistics saved to {output_path}')
        return

    print(f'Statistics saved to {output_path}')


def write_method_statistics():
    if not COMPARISON_CSV.exists():
        print(f'No comparison data found at {COMPARISON_CSV}')
        return

    with COMPARISON_CSV.open(newline='', encoding='utf-8') as csv_file:
        rows = list(csv.DictReader(csv_file))

    accepted_rows = [
        row for row in rows
        if row.get('reference_accepted', '').lower() == 'true'
    ]
    if not accepted_rows:
        print('No comparisons with an accepted reference were found.')
        return

    fields = [
        'method', 'accepted_reference_runs', 'comparison_runs', 'agreements',
        'disagreements', 'agreement_rate_percent',
        'mean_angle_difference_degrees', 'median_angle_difference_degrees',
        'mean_position_difference_pixels', 'median_position_difference_pixels',
        'mean_elapsed_seconds', 'median_elapsed_seconds',
    ]
    summaries = []

    for method_name in SUPPORTED_METHODS:
        method_rows = [row for row in accepted_rows if row['method'] == method_name]
        if not method_rows:
            continue
        comparison_rows = [
            row for row in method_rows
            if row['validation_status'] in {'AGREES', 'DIFFERS'}
        ]
        agreements = sum(row['validation_status'] == 'AGREES' for row in comparison_rows)
        disagreements = sum(row['validation_status'] == 'DIFFERS' for row in comparison_rows)
        angle_differences = [
            float(row['angle_difference_degrees'])
            for row in comparison_rows
            if row['angle_difference_degrees']
        ]
        position_differences = [
            float(row['position_difference_pixels'])
            for row in comparison_rows
            if row['position_difference_pixels']
        ]
        elapsed_times = [float(row['elapsed_seconds']) for row in method_rows]

        def summarize(values):
            if not values:
                return ''
            return {
                'mean': round(statistics.mean(values), 3),
                'median': round(statistics.median(values), 3),
            }

        angle_summary = summarize(angle_differences)
        position_summary = summarize(position_differences)
        elapsed_summary = summarize(elapsed_times)
        summaries.append({
            'method': method_name,
            'accepted_reference_runs': len(method_rows),
            'comparison_runs': len(comparison_rows),
            'agreements': agreements,
            'disagreements': disagreements,
            'agreement_rate_percent': (
                round(100 * agreements / len(comparison_rows), 2)
                if comparison_rows else ''
            ),
            'mean_angle_difference_degrees': (
                angle_summary['mean'] if angle_summary else ''
            ),
            'median_angle_difference_degrees': (
                angle_summary['median'] if angle_summary else ''
            ),
            'mean_position_difference_pixels': (
                position_summary['mean'] if position_summary else ''
            ),
            'median_position_difference_pixels': (
                position_summary['median'] if position_summary else ''
            ),
            'mean_elapsed_seconds': elapsed_summary['mean'],
            'median_elapsed_seconds': elapsed_summary['median'],
        })

    write_statistics_csv(STATISTICS_CSV, fields, summaries)


def write_pixel_statistics():
    if not PIXEL_VALIDATION_CSV.exists():
        print(f'No pixel validation data found at {PIXEL_VALIDATION_CSV}')
        return

    with PIXEL_VALIDATION_CSV.open(newline='', encoding='utf-8') as csv_file:
        rows = list(csv.DictReader(csv_file))

    selected_rows = [
        row for row in rows
        if row.get('contains_target_pixel', '').lower() in {'true', 'false'}
    ]
    if not selected_rows:
        print('No selected target pixels were found.')
        return

    fields = [
        'method', 'selected_points', 'contained_count', 'miss_count',
        'containment_rate_percent', 'mean_box_distance_pixels',
        'median_box_distance_pixels', 'mean_elapsed_seconds', 'median_elapsed_seconds',
    ]
    summaries = []

    for method_name in SUPPORTED_METHODS:
        method_rows = [row for row in selected_rows if row['method'] == method_name]
        if not method_rows:
            continue
        hit_count = sum(
            row['contains_target_pixel'].lower() == 'true' for row in method_rows
        )
        box_distances = [float(row['target_box_distance_pixels']) for row in method_rows]
        elapsed_times = [float(row['elapsed_seconds']) for row in method_rows]
        summaries.append({
            'method': method_name,
            'selected_points': len(method_rows),
            'contained_count': hit_count,
            'miss_count': len(method_rows) - hit_count,
            'containment_rate_percent': round(100 * hit_count / len(method_rows), 2),
            'mean_box_distance_pixels': round(statistics.mean(box_distances), 3),
            'median_box_distance_pixels': round(statistics.median(box_distances), 3),
            'mean_elapsed_seconds': round(statistics.mean(elapsed_times), 3),
            'median_elapsed_seconds': round(statistics.median(elapsed_times), 3),
        })

    write_statistics_csv(PIXEL_STATISTICS_CSV, fields, summaries)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Compare template matching on shared rotated frames or run live.')
    parser.add_argument(
        '--stats-only',
        action='store_true',
        help='summarize existing method_comparison.csv without running image matching',
    )
    parser.add_argument(
        '--select-template',
        action='store_true',
        help='click the Egholm center again and regenerate its rotation templates',
    )
    parser.add_argument(
        '--show-results',
        action='store_true',
        help='show a plot for each trial; by default, annotated images are saved without popups',
    )
    parser.add_argument('--runs', type=int, default=100, help='number of seeded batch frames')
    parser.add_argument('--seed', type=int, default=0, help='shared random rotation seed')
    parser.add_argument('--angles', type=float, nargs='+', help='explicit batch angles; overrides --runs')
    parser.add_argument('--scale', type=float, default=size, help='scene and template scale (default: 0.07)')
    parser.add_argument('--scene', type=Path, default=SCRIPT_DIR / 'denmark.png')
    parser.add_argument('--template', type=Path, default=PROJECT_DIR / 'orb' / 'egeholm.png', help='template image for live mode')
    parser.add_argument('--live', action='store_true', help='run the shared video simulator with template matching')
    parser.add_argument('--fps', type=float, default=30, help='live source/display frames per second')
    parser.add_argument('--degrees-per-second', type=float, default=30, help='continuous live rotation speed')
    parser.add_argument('--duration', type=float, help='stop live playback after this many seconds')
    parser.add_argument('--frames', type=int, help='stop live playback after this many display frames')
    parser.add_argument('--headless', action='store_true', help='run live processing without a window')
    parser.add_argument('--output-dir', type=Path, help='live output folder')
    parser.add_argument(
        '--method', choices=SUPPORTED_METHODS, default=DEFAULT_METHOD,
        help=f'single matching method for batch or live mode (default: {DEFAULT_METHOD})',
    )
    arguments = parser.parse_args(argv)

    if arguments.runs < 1:
        parser.error('--runs must be positive')
    if not np.isfinite(arguments.scale) or arguments.scale <= 0:
        parser.error('--scale must be finite and positive')
    if arguments.seed < 0:
        parser.error('--seed must be non-negative')
    if arguments.angles is not None and not np.isfinite(arguments.angles).all():
        parser.error('--angles must be finite')

    if arguments.live:
        from live import main as live_main
        live_arguments = [
            '--detector', 'template', '--scene', str(arguments.scene),
            '--template', str(arguments.template), '--scale', str(arguments.scale),
            '--fps', str(arguments.fps), '--degrees-per-second', str(arguments.degrees_per_second),
            '--method', arguments.method,
        ]
        for flag, value in (
            ('--duration', arguments.duration), ('--frames', arguments.frames),
            ('--output-dir', arguments.output_dir),
        ):
            if value is not None:
                live_arguments.extend([flag, str(value)])
        if arguments.headless:
            live_arguments.append('--headless')
        return live_main(live_arguments)

    if arguments.stats_only:
        write_method_statistics()
        write_pixel_statistics()
    else:
        template_center = get_template_center(force_selection=arguments.select_template)
        if template_center is not None:
            scene = load_scene(arguments.scale, arguments.scene)
            bank = load_rotated_templates(arguments.scale)
            for frame in random_rotation_frames(
                scene, count=arguments.runs, seed=arguments.seed, angles=arguments.angles,
            ):
                TemplateMatching(
                    template_center, show_result=arguments.show_results,
                    frame=frame, rotated_templates=bank, scale=arguments.scale,
                    method_name=arguments.method,
                )
            write_method_statistics()
            write_pixel_statistics()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
