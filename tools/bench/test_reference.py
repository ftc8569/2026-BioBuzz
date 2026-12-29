import json
import tempfile
import unittest
from pathlib import Path

from run import ROOT, load_reference, verify


class ReferenceTest(unittest.TestCase):
    def test_missing_or_corrupt_reference_fails_before_timing(self):
        baseline = ROOT / "docs/performance/baseline.json"
        self.assertEqual(1288, sum(map(len, load_reference(baseline).values())))
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "reference.json"
            for change in (
                lambda d: d["cases"]["solver"].pop(),
                lambda d: d["traces"].pop("dog"),
                lambda d: d["traces"].update(hive=None),
                lambda d: d["traces"]["mech"].pop(),
                lambda d: d["traces"]["auto"].__setitem__(5, float("nan")),
            ):
                data = json.loads(baseline.read_text())
                change(data)
                source.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    load_reference(source)

    def test_a_matching_last_frame_cannot_hide_an_earlier_difference(self):
        with self.assertRaisesRegex(ValueError, "frame 2"):
            verify("case", [1, 2, 3], [1, 2.1, 3])
