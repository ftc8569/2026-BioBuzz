import json
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import trials


class FlywheelTrialsTest(unittest.TestCase):
    def test_exact_target_actual_duty_and_trim_bound(self):
        settings = trials.Settings(target_rpm=3240.5)
        scenario = trials.Scenario(
            kV=0.0026, battery_volts=(10.0, 12.0),
            intervals_seconds=(0.014, 0.028, 0.010),
        )
        capture = trials.simulate(settings, scenario)
        self.assertEqual(capture["end"], "COMPLETED")
        self.assertEqual(capture["settings"]["target_rpm"], 3240.5)
        self.assertEqual(capture["frames"][0][7], 0.020)
        self.assertEqual(capture["frames"][1][7], 0.014)
        self.assertEqual(capture["frames"][0][2], 1.0)
        self.assertTrue(all(abs(row[6]) <= 1.0 for row in capture["frames"]))
        summary = trials.score(capture)
        self.assertIsNotNone(summary["settling_seconds"])
        self.assertLess(abs(summary["final_second_bias_rpm"]), 3.0)

    def test_fit_recovers_plant_from_irregular_frames_with_voltage_saturation(self):
        expected_kv, expected_ka = 0.00268, 0.00037
        plant = trials.Scenario(
            kV=expected_kv, kA=expected_ka, battery_volts=(10.0, 14.0),
            intervals_seconds=(0.009, 0.018, 0.025),
        )
        capture = trials.simulate(trials.Settings(), plant)
        capture["frames"][2][3:5] = [12.0, False]
        capture["frames"][5][1] = None
        result = trials.fit([capture])
        self.assertEqual(result["transitions"], len(capture["frames"]) - 4)
        self.assertAlmostEqual(result["kV"], expected_kv, delta=1e-8)
        self.assertAlmostEqual(result["kA"], expected_ka, delta=1e-8)
        self.assertLess(result["one_step_rmse_rpm"], 0.001)
        self.assertLess(trials.score(capture)["valid_battery_fraction"], 1.0)

    def test_fit_rejects_partial_and_unexcited_trials(self):
        capture = trials.simulate(trials.Settings(), trials.Scenario())
        capture["end"] = "RELEASED"
        with self.assertRaisesRegex(ValueError, "completed trials"):
            trials.fit([capture])
        capture["end"] = "COMPLETED"
        for row in capture["frames"]:
            row[1] = 3240
        with self.assertRaisesRegex(ValueError, "100 RPM"):
            trials.fit([capture])

    def test_capture_bounds_and_order(self):
        with patch.object(trials, "MAX_FRAMES", 2):
            capture = trials.simulate(trials.Settings(), trials.Scenario())
        self.assertEqual(capture["end"], "BUFFER_FULL")
        capture["frames"][1][0] = capture["frames"][0][0]
        with self.assertRaisesRegex(ValueError, "strictly increase"):
            trials.score(capture)

    def test_candidate_comparison_uses_same_plant(self):
        ranking = trials.compare({
            "scenario": {"kV": 0.00265, "disturbance_seconds": 2.0, "disturbance_rpm": 300},
            "candidates": {"trim": {}, "base": {"trim_gain": 0}},
        })
        self.assertEqual([item["candidate"] for item in ranking], ["trim", "base"])
        self.assertLess(abs(ranking[0]["final_second_bias_rpm"]), 2.0)

    def test_machine_session_validates_apply_observes_and_stops(self):
        requests = [
            {"action": "read"},
            {"action": "apply", "settings": {"target_rpm": 3240.5}},
            {"action": "run"},
            {"action": "apply", "settings": {"target_rpm": 2000}},
            {"action": "observe", "max_frames": 3},
            {"action": "stop"},
            {"action": "observe"},
        ]
        script = Path(__file__).with_name("trials.py")
        process = subprocess.run(
            [sys.executable, str(script), "session"],
            input="".join(json.dumps({"request_id": index, **item}) + "\n"
                          for index, item in enumerate(requests)),
            capture_output=True, text=True, check=True,
        )
        responses = [json.loads(line) for line in process.stdout.splitlines()]
        self.assertEqual([row["request_id"] for row in responses], list(range(len(requests))))
        self.assertEqual(responses[0]["result"]["settings"]["target_rpm"], 3240)
        self.assertIn("running trial", responses[3]["error"])
        self.assertEqual(len(responses[4]["result"]["frames"]), 3)
        self.assertEqual(responses[5]["result"]["settings"]["target_rpm"], 3240.5)
        self.assertEqual(responses[5]["result"]["end"], "CANCELED")
        self.assertEqual(responses[5]["result"], responses[6]["result"])


if __name__ == "__main__":
    unittest.main()
