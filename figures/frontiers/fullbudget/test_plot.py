"""Numerical unit tests. Small in-memory fixtures are never benchmark records."""
import io
import subprocess
import sys
from tempfile import TemporaryDirectory
from pathlib import Path
import unittest
from uuid import uuid4

import numpy as np

from plot import FIELDS, draw, load_calls, paper_registry, summarize, write_tables


def parse(lines, final=False):
    head = ",".join(FIELDS + ["expected_trials"])
    return load_calls(io.StringIO(head + "\n" + "\n".join(lines)), final)


def event(case, t, j, candidate=1, trial=1):
    return f"P,{case},{trial},complete,{candidate},{t},1,0,{j},1"


class TestElapsedTime(unittest.TestCase):
    def test_survey_scope(self):
        scope = paper_registry()
        self.assertEqual(len(scope), 12)
        self.assertEqual(12 * sum(scope.values()), 2580)
        self.assertIn("BiRRT_HC", scope)
        self.assertEqual(list(scope.values()).count(30), 7)
        self.assertEqual(list(scope.values()).count(1), 5)
        head = ",".join(FIELDS)
        records = [f"{p},{c},{r},complete,,,,," for p, n in scope.items()
                   for c in range(1, 13) for r in range(1, n+1)]
        calls = load_calls(io.StringIO("\n".join([head]+records)), True, scope)
        self.assertEqual(len(calls), 2580)
        self.assertEqual(set(p for p, _, _ in calls), set(scope))
        with self.assertRaises(ValueError):
            load_calls(io.StringIO("\n".join([head]+records[:-1])), True, scope)

        for bad in ["Other,1,1,complete,,,,,", records[0]]:
            with self.assertRaises(ValueError):
                summarize(load_calls(io.StringIO("\n".join([head, *records, bad])), True, scope))
        with self.assertRaisesRegex(ValueError, "seed"):
            load_calls(io.StringIO(head + ",seed\n" + records[0] + ",1"), True, scope)

    def test_per_call_evidence(self):
        script = Path(__file__).resolve().parents[1] / "audit_calls.py"
        run = subprocess.run([sys.executable, "-B", str(script)], check=True,
                             text=True, capture_output=True)
        self.assertIn("1,201 / 1,686 = 71.23%", run.stdout)
        self.assertIn("Every row matches calls.csv.", run.stdout)

    def test_published_figure(self):
        script = Path(__file__).resolve().parents[1] / "reconstruct.py"
        with TemporaryDirectory() as output:
            subprocess.run([sys.executable, "-B", str(script), output, "--tables-only"], check=True)
            for name, count in (("summary", 12), ("curves", 8481), ("frontier", 8470),
                                ("frontier_groups", 15)):
                content = (Path(output) / (name + ".csv")).read_text(encoding="utf-8-sig")
                self.assertEqual(len(content.splitlines()), count + 1)

    def test_strict_front_and_cutoff(self):
        data = [event(1, 2, 100), event(1, 4, 102, 2), event(1, 5, 90, 3),
                event(1, 6, 90, 4), event(1, 100, 50, 5), event(1, 100.001, 1, 6)]
        summary, lines, points = summarize(parse(data[::-1]))
        self.assertEqual([x[4] for x in points], [2, 5, 100])
        self.assertEqual(summary[0][10], 1)
        np.testing.assert_allclose(np.array(lines["P"], dtype=float)[:, 4], [1, .9, .5])

    def test_late_first_score_has_no_initial_point(self):
        data = [event(1, 4, 20), event(1, 8, 5, 2), event(2, 78, 4)]
        _, lines, points = summarize(parse(data))
        times, coverage, n, _, med, _, repeated = np.array(lines["P"], dtype=float).T
        np.testing.assert_array_equal(times, [4, 8, 78, 100])
        np.testing.assert_array_equal(coverage, [1, 1, 2, 2])
        np.testing.assert_array_equal(n, [2, 2, 2, 2])
        np.testing.assert_array_equal(repeated, [0, 0, 0, 0])
        np.testing.assert_allclose(med, [1, .5, .5, .5])
        self.assertEqual([x[4] for x in points if x[1] == 2], [78])

    def test_incomplete_and_unscored(self):
        lines = ["P,1,1,pending,,,,,,1", "P,2,1,error,,,,,,1",
                 "P,3,1,running,1,0.2,1,0,1,1", "P,4,1,complete,,,,,,1",
                 "P,5,1,complete,1,3,0,,,1", "P,6,1,complete,1,5,1,2,,1"]
        rows, curves, points = summarize(parse(lines))
        self.assertEqual(rows[0][1:8], [6, 3, 1, 1, 1, 3, 0])
        self.assertEqual((curves, points), ({}, []))
        self.assertIsNone(rows[0][13])
        with self.assertRaises(ValueError):
            parse(lines, final=True)

    def test_repeated_trials_and_quantiles(self):
        data = [event(1, 10, 4), event(1, 15, 1, 2), event(2, 17, 4),
                event(1, 8, 1, trial=2), event(1, 19, .8, candidate=2, trial=2)]
        _, curves, _ = summarize(parse([x[:-1] + "30" for x in data]))
        q = np.array(curves["P"], dtype=float)[:, 3:6]
        # Case 1 ends at [.25, .80]. The single run in case 2 ends at 1.
        np.testing.assert_allclose(q[-1], np.sqrt([.3875, .525, .6625]))
        self.assertTrue(np.all(np.diff(q[:, 1]) <= 0))
        self.assertEqual(curves["P"][-1][-1], 1)

    def test_different_cases_do_not_create_a_band(self):
        data = [event(1, 1, 2), event(1, 2, 1, 2), event(2, 1, 5, trial=2)]
        _, curves, _ = summarize(parse([x[:-1] + "30" for x in data]))
        self.assertTrue(all(row[3] is None and row[5] is None for row in curves["P"]))
        self.assertAlmostEqual(curves["P"][-1][4], np.sqrt(.5))

    def test_band_starts_only_after_second_score_in_one_case(self):
        data = [event(1, 1, 2), event(1, 2, 1, 2), event(1, 8, 5, trial=2)]
        _, curves, _ = summarize(parse([x[:-1] + "30" for x in data]))
        self.assertEqual([x[-1] for x in curves["P"]], [0, 0, 1, 1])
        self.assertIsNone(curves["P"][1][3])
        self.assertIsNone(curves["P"][1][5])
        np.testing.assert_allclose(curves["P"][2][3:6], [.625, .75, .875])

    def test_equal_clock_and_cost(self):
        data = [event(1, 4, 20), event(1, 4, 10, 2), event(1, 5, 10, 3)]
        _, curves, points = summarize(parse(data))
        self.assertEqual(len(points), 1)
        self.assertEqual(points[0][-3:], [10, 20, .5])
        self.assertAlmostEqual(curves["P"][0][4], .5)

    def test_bad_clock_duplicate_and_invalid_cost_are_rejected(self):
        for invalid in [event(1, 3, 1, 2), event(1, 6, 1), event(1, 6, "nan", 2),
                        event(1, 6, -2, 2), "P,1,1,complete,2,7,1,1,1,1",
                        "P,1,1,complete,2,7,0,,15,1", "P,1,1,complete,2,7,1,0,,1"]:
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                summarize(parse([event(1, 4, 12), invalid]))

    def test_final_completeness_and_files(self):
        data = [event(c, .3, 35) for c in range(1, 13)]
        with self.assertRaises(ValueError):
            parse(data[:-1], final=True)
        with self.assertRaises(ValueError):
            parse([x[:-1] + "30" for x in data], final=True)
        summary, curves, points = summarize(parse(data, final=True))
        path = Path.cwd() / ("plot-test-" + uuid4().hex)
        path.mkdir()
        try:
            write_tables(path, summary, curves, points)
            draw(path, {"DirectMap": curves["P"]})
            self.assertTrue((path / "cost-frontiers.pdf").read_bytes().startswith(b"%PDF-"))
            self.assertTrue((path / "cost-frontiers.png").read_bytes().startswith(b"\x89PNG"))
            self.assertEqual(len((path / "frontier.csv").read_text().splitlines()), 13)
        finally:
            for name in ("cost-frontiers.pdf", "cost-frontiers.png", "frontier.csv",
                         "summary.csv", "curves.csv"):
                (path / name).unlink(missing_ok=True)
            path.rmdir()


if __name__ == "__main__":
    unittest.main()
