#!/usr/bin/env python3
"""Generate auditable LaTeX tables from Blur_test's per-image results.csv."""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation, ROUND_HALF_UP, localcontext
from pathlib import Path
from typing import Iterable


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_RESULTS = SCRIPT_DIR / "results.csv"
DEFAULT_OUTPUT = SCRIPT_DIR / "latex_tables"
FPS = Decimal("60")
EXPOSURE_FRACTION = Decimal("1")
PIXEL_PITCH_DEG = Decimal("0.0035")
ATTITUDE_SUCCESS_THRESHOLD_DEG = Decimal("5")
EXPECTED_TEMPLATE_COUNT = 8
PI = Decimal("3.1415926535897932384626433832795028841971")
DATASET_DESCRIPTIONS = {
    "full_1810": "test imagery acquired within a few days of the template reference imagery",
    "full_spring2025": "test imagery acquired approximately 13 months before the template reference imagery",
    "spring2025": "test imagery acquired approximately 13 months before the template reference imagery",
}

REQUIRED_FIELDS = {
    "image",
    "mosaic",
    "start_tilt_deg",
    "roll_deg",
    "blur_angle_deg",
    "step",
    "keypoints",
    "templates_found",
    "nadir_deg",
    "absolute_error_deg",
    "templates",
    "orb_exit_code",
}
SCENARIO_PATH = re.compile(
    r"(?:^|[/\\])(?:sim_)?nadir(?P<tilt>-?(?:\d+(?:p\d*)?|p\d+))"
    r"_az(?P<azimuth>-?(?:\d+(?:p\d*)?|p\d+))"
    r"_roll(?P<roll>-?(?:\d+(?:p\d*)?|p\d+))(?:_|[/\\]|$)"
)
FOUND_TEMPLATE = re.compile(
    r"^(?P<name>.+?)\s+(?P<matches>\d+)\s+matches,\s*"
    r"(?P<kept>\d+)\s+kept,\s*\((?P<x>\d+),\s*(?P<y>\d+)\)$"
)
MISSING_TEMPLATE = re.compile(
    r"^(?P<name>.+?)\s+not found\s+\((?P<matches>\d+)\s+matches,\s*"
    r"(?P<kept>\d+)\s+kept\)$"
)


@dataclass(frozen=True)
class TemplateResult:
    found: bool
    matches: int
    kept: int


@dataclass(frozen=True)
class ImageResult:
    image: str
    mosaic: str
    start_tilt: Decimal
    azimuth: Decimal
    roll: Decimal
    blur: Decimal
    step: int
    keypoints: int
    nadir: Decimal | None
    absolute_error: Decimal | None
    templates: dict[str, TemplateResult]


Scenario = tuple[str, Decimal, Decimal]


@dataclass(frozen=True)
class StepSummary:
    scenario: Scenario
    step: int
    blur: Decimal
    images: tuple[ImageResult, ...]
    keypoints_mean: Decimal
    keypoints_sd: Decimal
    landmark_detections: int
    landmark_opportunities: int
    valid_attitudes: int
    attitudes_within_5_deg: int
    mean_nadir: Decimal | None
    mean_absolute_error: Decimal | None
    max_absolute_error: Decimal | None


def parse_decimal(value: str, field: str, location: str) -> Decimal:
    try:
        number = Decimal(value.strip())
    except (InvalidOperation, AttributeError):
        raise ValueError(f"{location}: invalid {field}: {value!r}") from None
    if not number.is_finite():
        raise ValueError(f"{location}: non-finite {field}: {value!r}")
    return number


def parse_integer(value: str, field: str, location: str) -> int:
    number = parse_decimal(value, field, location)
    if number != number.to_integral_value():
        raise ValueError(f"{location}: {field} must be an integer, got {value!r}")
    return int(number)


def parse_path_angles(image_path: str, location: str) -> tuple[Decimal, Decimal, Decimal]:
    match = SCENARIO_PATH.search(image_path)
    if not match:
        raise ValueError(
            f"{location}: cannot read nadir/azimuth/roll from image path "
            f"{image_path!r}; expected a nadir..._az..._roll... folder"
        )

    def angle(name: str) -> Decimal:
        return parse_decimal(match.group(name).replace("p", "."), name, location)

    return angle("tilt"), angle("azimuth"), angle("roll")


def parse_templates(value: str, location: str) -> dict[str, TemplateResult]:
    if not value.strip():
        raise ValueError(f"{location}: template output is empty")

    parsed: dict[str, TemplateResult] = {}
    for segment in value.split(";"):
        text = segment.strip()
        found = FOUND_TEMPLATE.fullmatch(text)
        missing = MISSING_TEMPLATE.fullmatch(text)
        match = found or missing
        if not match:
            raise ValueError(f"{location}: cannot parse template result: {text!r}")
        name = match.group("name").strip()
        if not name or name in parsed:
            raise ValueError(f"{location}: empty or duplicate template name {name!r}")
        parsed[name] = TemplateResult(
            found=found is not None,
            matches=int(match.group("matches")),
            kept=int(match.group("kept")),
        )
    return parsed


def read_results(path: Path) -> tuple[list[ImageResult], tuple[str, ...]]:
    try:
        source = path.open("r", encoding="utf-8-sig", newline="")
    except OSError as error:
        raise ValueError(f"Cannot open results CSV {path}: {error}") from error

    with source:
        reader = csv.DictReader(source)
        if reader.fieldnames is None:
            raise ValueError(f"{path}: CSV has no header")
        missing_fields = REQUIRED_FIELDS.difference(reader.fieldnames)
        if missing_fields:
            raise ValueError(
                f"{path}: missing required columns: {', '.join(sorted(missing_fields))}"
            )

        records: list[ImageResult] = []
        template_names: set[str] = set()
        seen_images: set[str] = set()
        for line_number, row in enumerate(reader, start=2):
            location = f"{path}:{line_number}"
            image_path = (row.get("image") or "").strip()
            if not image_path:
                raise ValueError(f"{location}: image path is empty")
            if image_path in seen_images:
                raise ValueError(f"{location}: duplicate image row {image_path!r}")
            seen_images.add(image_path)

            exit_code = parse_integer(row["orb_exit_code"], "orb_exit_code", location)
            if exit_code != 0:
                raise ValueError(
                    f"{location}: orb_exit_code is {exit_code}; refusing incomplete results"
                )

            keypoints_value = row["keypoints"].strip()
            if not keypoints_value:
                raise ValueError(f"{location}: keypoints are missing")
            keypoints = parse_integer(keypoints_value, "keypoints", location)
            if keypoints < 0:
                raise ValueError(f"{location}: keypoints cannot be negative")

            start_tilt = parse_decimal(row["start_tilt_deg"], "start_tilt_deg", location)
            roll = parse_decimal(row["roll_deg"], "roll_deg", location)
            mosaic = row["mosaic"].strip()
            if not mosaic:
                raise ValueError(f"{location}: mosaic is empty")
            path_tilt, azimuth, path_roll = parse_path_angles(image_path, location)
            if path_tilt != start_tilt or path_roll != roll:
                raise ValueError(
                    f"{location}: folder angles do not match CSV metadata "
                    f"(path tilt/roll {path_tilt}/{path_roll}, "
                    f"CSV {start_tilt}/{roll})"
                )

            blur = parse_decimal(row["blur_angle_deg"], "blur_angle_deg", location)
            step_number = parse_decimal(row["step"], "step", location)
            if step_number < 0 or step_number != step_number.to_integral_value():
                raise ValueError(f"{location}: step must be a non-negative integer")
            step = int(step_number)
            if blur < 0:
                raise ValueError(f"{location}: blur angle cannot be negative")

            nadir_text = row["nadir_deg"].strip()
            error_text = row["absolute_error_deg"].strip()
            if bool(nadir_text) != bool(error_text):
                raise ValueError(
                    f"{location}: nadir_deg and absolute_error_deg must both be present "
                    "or both be blank"
                )
            nadir = (
                parse_decimal(nadir_text, "nadir_deg", location) if nadir_text else None
            )
            absolute_error = (
                parse_decimal(error_text, "absolute_error_deg", location)
                if error_text
                else None
            )
            if nadir is not None:
                expected_error = abs(nadir - start_tilt)
                if abs(expected_error - absolute_error) > Decimal("0.0001"):
                    raise ValueError(
                        f"{location}: absolute_error_deg does not match "
                        f"abs(nadir_deg - start_tilt_deg) "
                        f"({absolute_error} vs {expected_error})"
                    )

            templates = parse_templates(row["templates"], location)
            template_names.update(templates)
            listed_found = int(
                parse_decimal(row["templates_found"], "templates_found", location)
            )
            actual_found = sum(result.found for result in templates.values())
            if listed_found != actual_found:
                raise ValueError(
                    f"{location}: templates_found is {listed_found}, parsed {actual_found}"
                )

            records.append(
                ImageResult(
                    image=image_path,
                    mosaic=mosaic,
                    start_tilt=start_tilt,
                    azimuth=azimuth,
                    roll=roll,
                    blur=blur,
                    step=step,
                    keypoints=keypoints,
                    nadir=nadir,
                    absolute_error=absolute_error,
                    templates=templates,
                )
            )

    if not records:
        raise ValueError(f"{path}: no image records")
    expected_templates = tuple(sorted(template_names))
    if len(expected_templates) != EXPECTED_TEMPLATE_COUNT:
        raise ValueError(
            f"{path}: expected {EXPECTED_TEMPLATE_COUNT} landmark templates, "
            f"found {len(expected_templates)}: {', '.join(expected_templates)}"
        )
    for record in records:
        if tuple(sorted(record.templates)) != expected_templates:
            raise ValueError(
                f"{record.image}: template set differs from other images; "
                "refusing to compute rates with inconsistent denominators"
            )
    return records, expected_templates


def population_sd(values: Iterable[Decimal], mean: Decimal) -> Decimal:
    items = tuple(values)
    if not items:
        raise ValueError("Cannot calculate standard deviation of no observations")
    with localcontext() as context:
        context.prec = 32
        variance = sum((value - mean) ** 2 for value in items) / Decimal(len(items))
        return variance.sqrt()


def make_summaries(
    records: list[ImageResult], template_names: tuple[str, ...]
) -> list[StepSummary]:
    scenarios: dict[Scenario, dict[int, list[ImageResult]]] = defaultdict(
        lambda: defaultdict(list)
    )
    seen_observations: set[tuple[Scenario, Decimal, int]] = set()
    for record in records:
        scenario = (record.mosaic, record.start_tilt, record.azimuth)
        observation = (scenario, record.roll, record.step)
        if observation in seen_observations:
            raise ValueError(
                "Duplicate roll observation for "
                f"{record.mosaic}, start-nadir {record.start_tilt}, "
                f"azimuth {record.azimuth}, roll {record.roll}, step {record.step}. "
                "Avoid averaging duplicate runs as if they were distinct roll angles."
            )
        seen_observations.add(observation)
        scenarios[scenario][record.step].append(record)

    summaries: list[StepSummary] = []
    for scenario, steps in sorted(scenarios.items()):
        if 0 not in steps:
            raise ValueError(f"{scenario}: missing unblurred reference step 0")
        step_numbers = sorted(steps)
        if step_numbers != list(range(step_numbers[-1] + 1)):
            raise ValueError(f"{scenario}: blur steps are not continuous from step 0")
        reference_rolls = {record.roll for record in steps[0]}
        if len(reference_rolls) != len(steps[0]):
            raise ValueError(f"{scenario}: duplicate roll at step 0")

        for step_number in step_numbers:
            observations = sorted(steps[step_number], key=lambda item: item.roll)
            rolls = {record.roll for record in observations}
            if rolls != reference_rolls:
                raise ValueError(
                    f"{scenario}, step {step_number}: roll set differs from step 0 "
                    f"({sorted(rolls)} vs {sorted(reference_rolls)})"
                )
            blur_values = {record.blur for record in observations}
            if len(blur_values) != 1:
                raise ValueError(
                    f"{scenario}, step {step_number}: inconsistent blur angles "
                    f"across rolls: {sorted(blur_values)}"
                )
            blur = next(iter(blur_values))
            if step_number == 0 and blur != 0:
                raise ValueError(f"{scenario}: step 0 must have zero blur, got {blur}")
            if step_number and blur <= 0:
                raise ValueError(
                    f"{scenario}, step {step_number}: blur angle must be positive"
                )
            keypoint_values = [Decimal(record.keypoints) for record in observations]
            keypoints_mean = sum(keypoint_values) / Decimal(len(keypoint_values))
            nadir_values = [record.nadir for record in observations if record.nadir is not None]
            error_values = [
                record.absolute_error
                for record in observations
                if record.absolute_error is not None
            ]
            summaries.append(
                StepSummary(
                    scenario=scenario,
                    step=step_number,
                    blur=blur,
                    images=tuple(observations),
                    keypoints_mean=keypoints_mean,
                    keypoints_sd=population_sd(keypoint_values, keypoints_mean),
                    landmark_detections=sum(
                        result.found
                        for record in observations
                        for result in record.templates.values()
                    ),
                    landmark_opportunities=len(observations) * len(template_names),
                    valid_attitudes=len(nadir_values),
                    attitudes_within_5_deg=sum(
                        record.absolute_error is not None
                        and record.absolute_error <= ATTITUDE_SUCCESS_THRESHOLD_DEG
                        for record in observations
                    ),
                    mean_nadir=(
                        sum(nadir_values) / Decimal(len(nadir_values))
                        if nadir_values
                        else None
                    ),
                    mean_absolute_error=(
                        sum(error_values) / Decimal(len(error_values))
                        if error_values
                        else None
                    ),
                    max_absolute_error=max(error_values) if error_values else None,
                )
            )

    return summaries


def validate_unblurred_baselines(summaries: list[StepSummary]) -> None:
    for summary in summaries:
        if summary.step != 0:
            continue
        if (
            summary.mean_absolute_error is None
            or summary.mean_absolute_error > ATTITUDE_SUCCESS_THRESHOLD_DEG
        ):
            mosaic, start_tilt, azimuth = summary.scenario
            error = (
                decimal_text(summary.mean_absolute_error)
                if summary.mean_absolute_error is not None
                else "no attitude estimates"
            )
            raise ValueError(
                f"{mosaic}, start-nadir {start_tilt}, azimuth {azimuth}: "
                f"unblurred mean attitude error is {error}; must be at most "
                f"{ATTITUDE_SUCCESS_THRESHOLD_DEG} degrees. Check the satellite "
                "position inputs before generating report tables."
            )


def decimal_text(value: Decimal | None) -> str:
    if value is None:
        return ""
    return format(value.normalize(), "f")


def fixed(value: Decimal, places: int = 2) -> str:
    quantum = Decimal(1).scaleb(-places)
    return format(value.quantize(quantum, rounding=ROUND_HALF_UP), "f")


def latex_escape(text: str) -> str:
    replacements = {
        "\\": r"\textbackslash{}",
        "&": r"\&",
        "%": r"\%",
        "$": r"\$",
        "#": r"\#",
        "_": r"\_",
        "{": r"\{",
        "}": r"\}",
    }
    return "".join(replacements.get(character, character) for character in text)


def dataset_description(mosaic: str) -> str:
    description = DATASET_DESCRIPTIONS.get(mosaic.lower())
    if description is not None:
        return description
    return f"mosaic \\texttt{{{latex_escape(mosaic)}}}"


def label_part(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9]+", "_", value).strip("_").lower()
    return cleaned or "value"


def angular_velocity_mrad_s(blur_deg: Decimal) -> Decimal:
    with localcontext() as context:
        context.prec = 32
        return blur_deg * FPS * Decimal(1000) * PI / Decimal(180) / EXPOSURE_FRACTION


def write_audit_csv(path: Path, summaries: list[StepSummary]) -> None:
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "mosaic",
                "start_tilt_deg",
                "azimuth_deg",
                "step",
                "blur_angle_deg",
                "pixel_pitch_equivalents",
                "angular_velocity_mrad_s",
                "roll_count",
                "keypoints_mean",
                "keypoints_population_sd",
                "landmark_detections",
                "landmark_opportunities",
                "valid_attitudes",
                "mean_nadir_deg",
                "mean_absolute_error_deg",
            ]
        )
        for summary in summaries:
            writer.writerow(
                [
                    summary.scenario[0],
                    decimal_text(summary.scenario[1]),
                    decimal_text(summary.scenario[2]),
                    summary.step,
                    decimal_text(summary.blur),
                    decimal_text(summary.blur / PIXEL_PITCH_DEG),
                    decimal_text(angular_velocity_mrad_s(summary.blur)),
                    len(summary.images),
                    decimal_text(summary.keypoints_mean),
                    decimal_text(summary.keypoints_sd),
                    summary.landmark_detections,
                    summary.landmark_opportunities,
                    summary.valid_attitudes,
                    decimal_text(summary.mean_nadir),
                    decimal_text(summary.mean_absolute_error),
                ]
            )


def write_overview_tex(path: Path, summaries: list[StepSummary]) -> None:
    groups: dict[Scenario, list[StepSummary]] = defaultdict(list)
    for summary in summaries:
        groups[summary.scenario].append(summary)

    with path.open("w", encoding="utf-8", newline="\n") as output:
        output.write("% Generated by tests/generate_blur_tables.py; do not edit values manually.\n")
        for scenario, rows in sorted(groups.items()):
            mosaic, start_tilt, azimuth = scenario
            scenario_id = (
                f"{label_part(mosaic)}_nadir_{label_part(decimal_text(start_tilt))}"
                f"_az_{label_part(decimal_text(azimuth))}"
            )
            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\small" "\n"
                r"\resizebox{\textwidth}{!}{" "\n"
                r"\begin{tabular}{rrrrrrrrr}" "\n"
                r"\toprule" "\n"
                r"Step & Blur [$^\circ$] & Pitch equiv. & "
                r"$\omega$ [mrad/s] & Keypoints (mean $\pm$ SD) & "
                r"Landmark detections & Attitude solutions & "
                r"Mean nadir [$^\circ$] & Mean abs. error [$^\circ$] \\" "\n"
                r"\midrule" "\n"
            )
            for row in sorted(rows, key=lambda item: item.step):
                roll_count = len(row.images)
                found_percent = (
                    Decimal(row.landmark_detections)
                    * 100
                    / Decimal(row.landmark_opportunities)
                )
                found_fraction = (
                    f"{row.landmark_detections}/{row.landmark_opportunities} "
                    f"({fixed(found_percent, 1)}\\%)"
                )
                nadir = fixed(row.mean_nadir, 4) if row.mean_nadir is not None else "---"
                attitude_error = (
                    fixed(row.mean_absolute_error, 4)
                    if row.mean_absolute_error is not None
                    else "---"
                )
                output.write(
                    f"{row.step} & {fixed(row.blur, 4)} & "
                    f"{fixed(row.blur / PIXEL_PITCH_DEG, 2)} & "
                    f"{fixed(angular_velocity_mrad_s(row.blur), 2)} & "
                    f"{fixed(row.keypoints_mean, 1)} $\\pm$ "
                    f"{fixed(row.keypoints_sd, 1)} & {found_fraction} & "
                    f"{row.valid_attitudes}/{roll_count} & {nadir} & "
                    f"{attitude_error} \\\\\n"
                )
            caption = (
                f"ORB and attitude results for {dataset_description(mosaic)}, "
                f"start-nadir {fixed(start_tilt, 2)}$^\\circ$, "
                f"azimuth {fixed(azimuth, 2)}$^\\circ$. "
                f"Roll statistics describe the {len(rows[0].images)} tested "
                "roll orientations. Pitch equivalents use 0.0035$^\\circ$ per "
                "nominal pixel-pitch unit; they are not a uniform measured smear "
                "across the image. Angular velocity assumes 60 FPS and a full-frame "
                "exposure. Landmark detections are successful template/roll "
                "detections out of all tested template/roll opportunities. "
                "Nadir and error means use only successful attitude "
                "estimates; the solution count gives their denominator."
            )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}}" "\n"
                f"\\caption{{{caption}}}\n"
                f"\\label{{tab:blur_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )


def write_landmark_tex(
    path: Path, summaries: list[StepSummary], template_names: tuple[str, ...]
) -> None:
    groups: dict[Scenario, list[StepSummary]] = defaultdict(list)
    for summary in summaries:
        groups[summary.scenario].append(summary)

    with path.open("w", encoding="utf-8", newline="\n") as output:
        output.write("% Generated by tests/generate_blur_tables.py; do not edit values manually.\n")
        for scenario, rows in sorted(groups.items()):
            mosaic, start_tilt, azimuth = scenario
            scenario_id = (
                f"{label_part(mosaic)}_nadir_{label_part(decimal_text(start_tilt))}"
                f"_az_{label_part(decimal_text(azimuth))}"
            )
            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\scriptsize" "\n"
                r"\resizebox{\textwidth}{!}{" "\n"
                f"\\begin{{tabular}}{{l{'c' * len(rows)}}}\n"
                r"\toprule" "\n"
                "Landmark & "
                + " & ".join(f"Step {row.step}" for row in sorted(rows, key=lambda item: item.step))
                + r" \\" "\n"
                r"\midrule" "\n"
            )
            for template_name in template_names:
                cells = []
                for row in sorted(rows, key=lambda item: item.step):
                    observations = [image.templates[template_name] for image in row.images]
                    found_count = sum(item.found for item in observations)
                    kept_mean = sum(Decimal(item.kept) for item in observations) / Decimal(
                        len(observations)
                    )
                    cells.append(f"{fixed(kept_mean, 1)} ({found_count}/{len(observations)})")
                output.write(
                    f"\\texttt{{{latex_escape(template_name)}}} & "
                    + " & ".join(cells)
                    + r" \\" "\n"
                )
            caption = (
                f"Per-landmark match retention for {dataset_description(mosaic)}, "
                f"start-nadir "
                f"{fixed(start_tilt, 2)}$^\\circ$, azimuth "
                f"{fixed(azimuth, 2)}$^\\circ$. Each cell shows mean retained "
                "matches across all tested roll orientations, followed by the "
                "number of those orientations where the landmark was detected."
            )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}}" "\n"
                f"\\caption{{{caption}}}\n"
                f"\\label{{tab:blur_landmarks_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )


def write_matrix_tex(
    path: Path, summaries: list[StepSummary], template_count: int
) -> None:
    groups: dict[
        tuple[str, Decimal], dict[Decimal, dict[int, StepSummary]]
    ] = defaultdict(lambda: defaultdict(dict))
    for summary in summaries:
        mosaic, start_tilt, azimuth = summary.scenario
        groups[(mosaic, azimuth)][start_tilt][summary.step] = summary

    with path.open("w", encoding="utf-8", newline="\n") as output:
        output.write("% Generated by tests/generate_blur_tables.py; do not edit values manually.\n")
        for (mosaic, azimuth), tilt_rows in sorted(groups.items()):
            start_tilts = sorted(tilt_rows)
            steps = sorted(
                {step for summaries_by_step in tilt_rows.values() for step in summaries_by_step}
            )
            roll_counts = {
                len(summary.images)
                for summaries_by_step in tilt_rows.values()
                for summary in summaries_by_step.values()
            }
            if len(roll_counts) != 1:
                raise ValueError(
                    f"{mosaic}, azimuth {azimuth}: roll observation count "
                    "differs across matrix cells"
                )
            roll_count = next(iter(roll_counts))
            blur_by_step: dict[int, Decimal] = {}
            for summaries_by_step in tilt_rows.values():
                for step, summary in summaries_by_step.items():
                    if step in blur_by_step and blur_by_step[step] != summary.blur:
                        raise ValueError(
                            f"{mosaic}, azimuth {azimuth}, step {step}: "
                            "blur angle differs across start-tilt scenarios"
                        )
                    blur_by_step[step] = summary.blur

            scenario_id = (
                f"{label_part(mosaic)}_az_{label_part(decimal_text(azimuth))}"
            )
            tilt_headers = " & ".join(fixed(tilt, 2) for tilt in start_tilts)
            column_spec = "l" + "c" * len(start_tilts)

            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\small" "\n"
                r"\setlength{\tabcolsep}{3pt}" "\n"
                f"\\begin{{tabular}}{{{column_spec}}}\n"
                r"\toprule" "\n"
                f"Blur [$^\\circ$] & {tilt_headers} \\\\\n"
                r"\midrule" "\n"
            )
            for step in steps:
                cells = []
                for start_tilt in start_tilts:
                    summary = tilt_rows[start_tilt].get(step)
                    if summary is None:
                        cells.append("---")
                        continue
                    cells.append(str(summary.attitudes_within_5_deg))
                output.write(
                    f"{fixed(blur_by_step[step], 4)} & "
                    + " & ".join(cells)
                    + r" \\" "\n"
                )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}" "\n"
                f"\\caption{{Attitude estimates within 5$^\\circ$ by blur "
                f"angle (rows) and "
                f"start tilt (columns) for {dataset_description(mosaic)}, "
                f"azimuth {fixed(azimuth, 2)}$^\\circ$. Each cell shows the "
                "number of successful attitude determinations within 5$^\\circ$ "
                f"of the configured start tilt, out of {roll_count} roll "
                "observations. Missing estimates count as failures.}\n"
                f"\\label{{tab:blur_attitude_success_matrix_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )

            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\small" "\n"
                r"\setlength{\tabcolsep}{3pt}" "\n"
                f"\\begin{{tabular}}{{{column_spec}}}\n"
                r"\toprule" "\n"
                f"Blur [$^\\circ$] & {tilt_headers} \\\\\n"
                r"\midrule" "\n"
            )
            for step in steps:
                cells = []
                for start_tilt in start_tilts:
                    summary = tilt_rows[start_tilt].get(step)
                    if (
                        summary is None
                        or summary.mean_absolute_error is None
                        or summary.max_absolute_error is None
                    ):
                        cells.append("---")
                        continue
                    cells.append(fixed(summary.mean_absolute_error, 3))
                output.write(
                    f"{fixed(blur_by_step[step], 4)} & "
                    + " & ".join(cells)
                    + r" \\" "\n"
                )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}" "\n"
                f"\\caption{{Mean absolute attitude error [$^\\circ$] by blur "
                f"angle (rows) and start tilt (columns) for "
                f"{dataset_description(mosaic)}, azimuth "
                f"{fixed(azimuth, 2)}$^\\circ$. Each cell shows the mean "
                "absolute error across available attitude determinations; "
                "missing estimates are excluded.}\n"
                f"\\label{{tab:blur_attitude_mean_error_matrix_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )

            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\small" "\n"
                r"\setlength{\tabcolsep}{3pt}" "\n"
                f"\\begin{{tabular}}{{{column_spec}}}\n"
                r"\toprule" "\n"
                f"Blur [$^\\circ$] & {tilt_headers} \\\\\n"
                r"\midrule" "\n"
            )
            for step in steps:
                cells = []
                for start_tilt in start_tilts:
                    summary = tilt_rows[start_tilt].get(step)
                    if summary is None or summary.max_absolute_error is None:
                        cells.append("---")
                        continue
                    cells.append(fixed(summary.max_absolute_error, 3))
                output.write(
                    f"{fixed(blur_by_step[step], 4)} & "
                    + " & ".join(cells)
                    + r" \\" "\n"
                )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}" "\n"
                f"\\caption{{Worst observed absolute attitude error "
                f"[$^\\circ$] by blur angle (rows) and start tilt (columns) "
                f"for {dataset_description(mosaic)}, azimuth "
                f"{fixed(azimuth, 2)}$^\\circ$. Each cell shows the largest "
                "absolute error among available attitude determinations; "
                "missing estimates are excluded.}\n"
                f"\\label{{tab:blur_attitude_worst_error_matrix_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )

            output.write(
                r"\begin{table}[htbp]" "\n"
                r"\centering" "\n"
                r"\small" "\n"
                r"\setlength{\tabcolsep}{3pt}" "\n"
                f"\\begin{{tabular}}{{{column_spec}}}\n"
                r"\toprule" "\n"
                f"Blur [$^\\circ$] & {tilt_headers} \\\\\n"
                r"\midrule" "\n"
            )
            for step in steps:
                cells = []
                for start_tilt in start_tilts:
                    summary = tilt_rows[start_tilt].get(step)
                    if summary is None:
                        cells.append("---")
                        continue
                    average_found = (
                        Decimal(summary.landmark_detections)
                        / Decimal(len(summary.images))
                    )
                    cells.append(fixed(average_found, 2))
                output.write(
                    f"{fixed(blur_by_step[step], 4)} & "
                    + " & ".join(cells)
                    + r" \\" "\n"
                )
            output.write(
                r"\bottomrule" "\n"
                r"\end{tabular}" "\n"
                f"\\caption{{Average detected templates by blur angle (rows) "
                f"and start tilt (columns) for {dataset_description(mosaic)}, "
                f"azimuth {fixed(azimuth, 2)}$^\\circ$. Each cell shows the "
                f"mean number of templates found per image, out of "
                f"{template_count} available templates, averaged across the "
                "roll observations.}\n"
                f"\\label{{tab:blur_template_matrix_{scenario_id}}}\n"
                r"\end{table}" "\n\n"
            )


def compare_averages(
    path: Path, records: list[ImageResult]
) -> int:
    grouped_raw: dict[tuple[str, Decimal, Decimal], list[ImageResult]] = defaultdict(list)
    for record in records:
        grouped_raw[(record.mosaic, record.start_tilt, record.blur)].append(record)

    try:
        source = path.open("r", encoding="utf-8-sig", newline="")
    except OSError as error:
        raise ValueError(f"Cannot open averages CSV {path}: {error}") from error
    with source:
        reader = csv.DictReader(source)
        required = {
            "mosaic",
            "start_tilt_deg",
            "blur_angle_deg",
            "roll_count",
            "image_count",
            "avg_keypoints",
            "avg_templates_found",
            "avg_nadir_deg",
            "avg_absolute_error_deg",
        }
        if reader.fieldnames is None or not required.issubset(reader.fieldnames):
            raise ValueError(f"{path}: averages CSV is missing required columns")
        average_rows = list(reader)

    by_key: dict[tuple[str, Decimal, Decimal], dict[str, str]] = {}
    for line_number, row in enumerate(average_rows, start=2):
        key = (
            row["mosaic"].strip().strip('"'),
            parse_decimal(row["start_tilt_deg"], "start_tilt_deg", f"{path}:{line_number}"),
            parse_decimal(row["blur_angle_deg"], "blur_angle_deg", f"{path}:{line_number}"),
        )
        if key in by_key:
            raise ValueError(f"{path}:{line_number}: duplicate average group {key}")
        by_key[key] = row

    def close_enough(actual: Decimal, expected: Decimal) -> bool:
        tolerance = max(Decimal("0.0001"), abs(expected) * Decimal("0.000001"))
        return abs(actual - expected) <= tolerance

    unchecked = 0
    for key, images in grouped_raw.items():
        if key not in by_key:
            raise ValueError(f"{path}: missing group {key} present in per-image results")
        row = by_key[key]
        location = f"{path}: group {key}"
        if int(row["image_count"]) != len(images):
            raise ValueError(
                f"{location}: image_count {row['image_count']} != {len(images)}"
            )
        if int(row["roll_count"]) != len({image.roll for image in images}):
            raise ValueError(
                f"{location}: roll_count {row['roll_count']} != "
                f"{len({image.roll for image in images})}"
            )
        expected_keypoints = sum(Decimal(image.keypoints) for image in images) / Decimal(
            len(images)
        )
        expected_landmarks = sum(
            Decimal(sum(item.found for item in image.templates.values())) for image in images
        ) / Decimal(len(images))
        expected_nadir_values = [image.nadir for image in images if image.nadir is not None]
        expected_error_values = [
            image.absolute_error for image in images if image.absolute_error is not None
        ]
        checks: list[tuple[str, Decimal | None]] = [
            ("avg_keypoints", expected_keypoints),
            ("avg_templates_found", expected_landmarks),
            (
                "avg_nadir_deg",
                sum(expected_nadir_values) / Decimal(len(expected_nadir_values))
                if expected_nadir_values
                else None,
            ),
            (
                "avg_absolute_error_deg",
                sum(expected_error_values) / Decimal(len(expected_error_values))
                if expected_error_values
                else None,
            ),
        ]
        for field, expected in checks:
            actual_text = row[field].strip()
            if expected is None:
                if actual_text:
                    raise ValueError(
                        f"{location}: {field} should be blank because no image has a value"
                    )
            else:
                if not actual_text:
                    raise ValueError(f"{location}: {field} is blank but raw rows have values")
                actual = parse_decimal(actual_text, field, location)
                if not close_enough(actual, expected):
                    raise ValueError(
                        f"{location}: {field} {actual} differs from recomputed {expected}"
                    )
        unchecked += 1

    extra_keys = set(by_key).difference(grouped_raw)
    if extra_keys:
        raise ValueError(
            f"{path}: contains average groups absent from per-image results: "
            f"{sorted(extra_keys)}"
        )
    return unchecked


def write_validation_report(
    path: Path,
    results_path: Path,
    averages_path: Path | None,
    records: list[ImageResult],
    summaries: list[StepSummary],
    checked_groups: int,
) -> None:
    with path.open("w", encoding="utf-8", newline="\n") as output:
        output.write(f"Input results: {results_path}\n")
        output.write(f"Input averages: {averages_path if averages_path else 'not checked'}\n")
        output.write(f"Image rows validated: {len(records)}\n")
        output.write(f"Mosaic/start-nadir/azimuth scenarios: {len({s.scenario for s in summaries})}\n")
        output.write(f"Blur-step groups: {len(summaries)}\n")
        output.write(f"Averages groups cross-checked: {checked_groups}\n")
        output.write("All ORB exit codes are zero; each step has the same unique roll set.\n")
        output.write(
            "Attitude means are calculated only from rows with nadir estimates; "
            "the valid-attitude count is retained in the overview.\n"
        )
        output.write(
            "Keypoint standard deviation is the population standard deviation "
            "across the tested roll orientations.\n"
        )
        output.write(
            "All unblurred scenario mean attitude errors are at most "
            f"{ATTITUDE_SUCCESS_THRESHOLD_DEG} degrees.\n"
        )
        output.write(
            f"Angular-velocity assumption: {FPS} FPS, "
            f"{EXPOSURE_FRACTION} full-frame exposure; "
            f"pixel-pitch reference: {PIXEL_PITCH_DEG} degrees.\n"
        )
        output.write("Step-0 attitude estimates by scenario:\n")
        for summary in summaries:
            if summary.step != 0:
                continue
            mosaic, start_tilt, azimuth = summary.scenario
            output.write(
                f"  {mosaic}, start-nadir {start_tilt} deg, azimuth {azimuth} deg: "
                f"{decimal_text(summary.mean_nadir) or 'no estimate'} deg estimated "
                f"nadir, mean absolute error "
                f"{decimal_text(summary.mean_absolute_error) or 'not available'} deg, "
                f"{summary.valid_attitudes}/{len(summary.images)} attitude solutions.\n"
            )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Build deterministic LaTeX tables from Blur_test per-image results."
    )
    parser.add_argument(
        "results_csv",
        nargs="?",
        type=Path,
        default=DEFAULT_RESULTS,
        help=f"Blur_test results.csv (default: {DEFAULT_RESULTS})",
    )
    parser.add_argument(
        "--averages",
        type=Path,
        help="optional averages.csv to cross-check against the per-image calculations",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=f"output folder (default: {DEFAULT_OUTPUT})",
    )
    args = parser.parse_args(argv)
    averages_path = args.averages
    if averages_path is None:
        candidate = args.results_csv.with_name("averages.csv")
        averages_path = candidate if candidate.is_file() else None

    try:
        records, template_names = read_results(args.results_csv)
        summaries = make_summaries(records, template_names)
        validate_unblurred_baselines(summaries)
        checked_groups = (
            compare_averages(averages_path, records)
            if averages_path is not None
            else 0
        )
        args.output_dir.mkdir(parents=True, exist_ok=True)
        write_audit_csv(args.output_dir / "blur_overview_summary.csv", summaries)
        write_overview_tex(args.output_dir / "blur_overview_tables.tex", summaries)
        write_landmark_tex(
            args.output_dir / "blur_landmark_tables.tex", summaries, template_names
        )
        write_matrix_tex(
            args.output_dir / "blur_matrix_tables.tex",
            summaries,
            len(template_names),
        )
        write_validation_report(
            args.output_dir / "validation_report.txt",
            args.results_csv,
            averages_path,
            records,
            summaries,
            checked_groups,
        )
    except (OSError, ValueError, csv.Error) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1

    print(f"Validated {len(records)} image rows across {len(summaries)} blur groups.")
    if checked_groups:
        print(f"Cross-checked {checked_groups} groups against {averages_path}.")
    print(f"Generated LaTeX and audit output in {args.output_dir}.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
