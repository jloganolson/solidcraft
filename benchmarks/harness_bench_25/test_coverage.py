"""Small offline regression cases for the HarnessBench clearance gate."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from evaluate import complete, inspect_sc_metadata


class CoverageTests(unittest.TestCase):
    def setUp(self):
        self.rows = [
            {"route": route, "pose": pose, "pass": name, "complete": True, "unchecked": [],
             "truncated": False, "budget_exceeded": False, "skipped_pairs": 0, "pairs_not_checked": 0,
             "raw_overlaps": 4, "exempted_overlaps": 2, "sheaths_checked": 0, "sheaths_skipped": []}
            for route in ("A", "B") for pose in (None, "slide=5") for name in ("chassis", "internal")
        ]
        self.coverage = dict(enabled=True, complete=True, omitted_bodies=[], passes=self.rows)
        self.result = dict(poses_checked=2, clearance_coverage=self.coverage)

    def test_pass_per_route_per_pose(self):
        self.assertTrue(complete(self.result, routes=["A", "B"]))
        self.assertFalse(complete(self.result, routes=["A", "B", "C"]))
        self.assertFalse(complete(self.result, clearance_mm=1.0))
        self.rows.extend([dict(p, **{"pass": "near"}) for p in self.rows if p["pass"] == "internal"])
        self.assertTrue(complete(self.result, clearance_mm=1.0))
        self.rows[-1] = self.rows[0]
        self.assertFalse(complete(self.result, clearance_mm=1.0))

    def test_expected_sheaths_per_pose(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "meta.json"
            segments = [{"covering": {"kind": "pet_braid"}}, {"covering": None}]
            specs = [dict(name="A", segments=segments), dict(name="B", segments=segments, wire_mode="bundle")]
            source.write_text(json.dumps({"features": [dict(type="harness_route", spec=s) for s in specs]}))
            counts = inspect_sc_metadata(source)["expected_sheaths"]
        self.assertEqual(counts, {"A": 1, "B": 0})
        for row in self.rows:
            if row["pass"] == "internal" and row["route"] == "A":
                row["sheaths_checked"] = 1
        self.assertTrue(complete(self.result, expected_sheaths=counts))
        for i in (1, 3):
            with patch.dict(self.rows[i], sheaths_checked=0):
                self.assertFalse(complete(self.result, expected_sheaths=counts))

    def test_incomplete_or_missing_results(self):
        for change in (dict(passes=self.rows[:-1]), dict(omitted_bodies=["wall"]), dict(complete=False)):
            with self.subTest(change=change.keys()), patch.dict(self.coverage, change):
                self.assertFalse(complete(self.result))
        for change in (dict(sheaths_skipped=["s"]), dict(exempted_overlaps=5), dict(truncated=True),
                       dict(unchecked=["A"]), dict(pose="wrong"), dict(budget_exceeded=True)):
            with self.subTest(change=change), patch.dict(self.rows[-1], change):
                self.assertFalse(complete(self.result))
        del self.rows[-1]["sheaths_checked"]
        self.assertFalse(complete(self.result))


if __name__ == "__main__":
    unittest.main()
