import csv
import sys
import tempfile
import unittest
from dataclasses import replace
from decimal import Decimal
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from generate_blur_tables import (
    dataset_description,
    make_summaries,
    read_results,
    validate_unblurred_baselines,
    write_matrix_tex,
)


FIELDS = [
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
]
TEMPLATE_NAMES = ("Alpha", "Beta", "Gamma", "Delta", "Epsilon", "Zeta", "Eta", "Theta")


def template_output(found_names):
    results = []
    for index, name in enumerate(TEMPLATE_NAMES):
        matches = 10 + index
        kept = 5 + index
        if name in found_names:
            results.append(f"{name} {matches} matches, {kept} kept, ({10 + index},{20 + index})")
        else:
            results.append(f"{name} not found ({matches} matches, {kept} kept)")
    return "; ".join(results)


def result_row(roll, step, keypoints, found_names, nadir="", error=""):
    return {
        "image": (
            f"nadir10_az90_roll{roll}/"
            f"sim_nadir10_az90_roll{roll}_blur_step_{step:02d}.png"
        ),
        "mosaic": "test_mosaic",
        "start_tilt_deg": "10",
        "roll_deg": str(roll),
        "blur_angle_deg": str(step * 0.0035),
        "step": str(step),
        "keypoints": str(keypoints),
        "templates_found": str(len(found_names)),
        "nadir_deg": nadir,
        "absolute_error_deg": error,
        "templates": template_output(found_names),
        "orb_exit_code": "0",
    }


class BlurTableGeneratorTests(unittest.TestCase):
    def write_results(self, rows):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        path = Path(temporary.name) / "results.csv"
        with path.open("w", encoding="utf-8", newline="") as output:
            writer = csv.DictWriter(output, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        return path

    def test_summarizes_rolls_and_counts_attitude_solutions(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}, "10.2", "0.2"),
            result_row(90, 0, 20, {"Beta"}, "9.8", "0.2"),
            result_row(0, 1, 14, {"Alpha"}),
            result_row(90, 1, 16, {"Alpha", "Beta"}, "10.1", "0.1"),
        ]
        records, template_names = read_results(self.write_results(rows))
        summaries = make_summaries(records, template_names)

        baseline, blurred = summaries
        self.assertEqual(baseline.keypoints_mean, 15)
        self.assertEqual(baseline.keypoints_sd, 5)
        self.assertEqual(baseline.landmark_detections, 2)
        self.assertEqual(baseline.landmark_opportunities, 16)
        self.assertEqual(baseline.valid_attitudes, 2)
        self.assertEqual(baseline.mean_nadir, 10)
        self.assertEqual(blurred.valid_attitudes, 1)
        self.assertEqual(blurred.mean_nadir, Decimal("10.1"))
        self.assertEqual(blurred.mean_absolute_error, Decimal("0.1"))

    def test_rejects_duplicate_roll_observations(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}),
            result_row(90, 0, 20, {"Beta"}),
        ]
        records, names = read_results(self.write_results(rows))
        duplicate = replace(records[0], image="other-run/" + records[0].image)
        with self.assertRaisesRegex(ValueError, "Duplicate roll observation"):
            make_summaries(records + [duplicate], names)

    def test_rejects_missing_roll_at_a_blur_step(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}),
            result_row(90, 0, 20, {"Beta"}),
            result_row(0, 1, 14, {"Alpha"}),
        ]
        records, names = read_results(self.write_results(rows))
        with self.assertRaisesRegex(ValueError, "roll set differs"):
            make_summaries(records, names)

    def test_matrix_reports_attitude_successes_and_average_templates(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}, "10.2", "0.2"),
            result_row(90, 0, 20, {"Beta"}, "4.8", "5.2"),
            result_row(0, 1, 14, {"Alpha"}),
            result_row(90, 1, 16, {"Alpha", "Beta"}, "10.1", "0.1"),
        ]
        records, template_names = read_results(self.write_results(rows))
        summaries = make_summaries(records, template_names)
        validate_unblurred_baselines(summaries)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "blur_matrix_tables.tex"
            write_matrix_tex(path, summaries, len(template_names))
            output = path.read_text(encoding="utf-8")

        self.assertEqual(output.count(r"\begin{table}"), 4)
        self.assertIn(r"Blur [$^\circ$] & 10.00", output)
        self.assertIn("0.0000 & 1 \\\\", output)
        self.assertIn("0.0000 & 2.700", output)
        self.assertIn("0.0000 & 5.200", output)
        self.assertIn("0.0035 & 0.100", output)
        self.assertIn("out of 2 roll observations", output)
        self.assertIn("1.00", output)
        self.assertIn("1.50", output)
        self.assertIn("out of 8 available templates", output)

    def test_matrix_writes_four_tables_for_each_dataset(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}, "10.2", "0.2"),
            result_row(90, 0, 20, {"Beta"}, "9.8", "0.2"),
        ]
        records, template_names = read_results(self.write_results(rows))
        nearby_records = [
            replace(record, mosaic="full_1810") for record in records
        ]
        spring_records = [
            replace(record, mosaic="full_spring2025") for record in records
        ]
        summaries = make_summaries(
            nearby_records + spring_records, template_names
        )

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "blur_matrix_tables.tex"
            write_matrix_tex(path, summaries, len(template_names))
            output = path.read_text(encoding="utf-8")

        self.assertEqual(output.count(r"\begin{table}"), 8)
        self.assertIn("acquired within a few days", output)
        self.assertIn("13 months before", output)

    def test_rejects_unblurred_baseline_error_over_five_degrees(self):
        rows = [
            result_row(0, 0, 10, {"Alpha"}, "0", "10"),
            result_row(90, 0, 20, {"Beta"}, "0", "10"),
            result_row(0, 1, 14, {"Alpha"}),
            result_row(90, 1, 16, {"Beta"}),
        ]
        records, template_names = read_results(self.write_results(rows))
        summaries = make_summaries(records, template_names)

        with self.assertRaisesRegex(ValueError, "must be at most 5 degrees"):
            validate_unblurred_baselines(summaries)

    def test_dataset_captions_use_template_relative_acquisition_timing(self):
        self.assertIn("within a few days", dataset_description("full_1810"))
        self.assertIn("13 months before", dataset_description("full_spring2025"))
        self.assertNotIn("full_1810", dataset_description("full_1810"))


if __name__ == "__main__":
    unittest.main()
