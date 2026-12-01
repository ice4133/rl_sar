# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Check benchmark numbers against signals with known answers."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ice_dynamic_metrics import disturbance_metrics, first_crossing, fit_sine, frequency_metrics, read_telemetry, settling_time, step_metrics


class DynamicMetricsTests(unittest.TestCase):
    def test_first_order_step(self):
        time = np.arange(0, 5, 0.005)
        output = 1 - np.exp(-time / 0.2)
        data = {"time": time, "vx": output, "vy": time * 0, "wz": time * 0,
                "yaw": time * 0, "x": time * 0, "y": time * 0, "policy_vx": np.ones_like(time)}
        result = step_metrics(data, "vx", [{"start": 0, "end": 5, "old": 0, "target": 1}], 0.02)[0]
        self.assertAlmostEqual(result["reach_90_s"], 0.2 * np.log(10), places=4)
        self.assertAlmostEqual(result["rise_10_90_s"], 0.2 * np.log(9), places=4)
        self.assertAlmostEqual(result["settling_s"], 0.6, places=3)
        self.assertEqual(result["overshoot_pct"], 0)

    def test_unreached_target_is_missing(self):
        t = np.arange(0, 2, 0.005)
        self.assertIsNone(first_crossing(t, t * 0.1, 0.9, 1))
        self.assertIsNone(settling_time(t, np.ones_like(t), 0.02))

    def test_stop_and_reverse_crossings(self):
        t = np.arange(0, 2, 0.005)
        self.assertAlmostEqual(first_crossing(t, 0.5 - t, 0.05, -1), 0.45)
        self.assertAlmostEqual(first_crossing(t, -0.5 + t, 0.4, 1), 0.9)

    def test_settling_requires_no_later_excursion(self):
        t = np.arange(0, 3, 0.01)
        error = np.zeros_like(t)
        error[(t > 1) & (t < 2)] = 0.1
        self.assertAlmostEqual(settling_time(t, error, 0.02), 2)
        error[t > 2.7] = 0.1
        self.assertIsNone(settling_time(t, error, 0.02))

    def test_known_sine_gain_and_phase_with_bias_and_drift(self):
        t = np.arange(0, 20, 0.005)
        f = 0.5
        source = 0.2 * np.sin(2 * np.pi * f * t)
        output = 0.16 * np.sin(2 * np.pi * f * t - np.pi / 6) + 0.03 + 0.001 * t
        data = {"time": t, "raw_vx": source, "cmd_vx": source, "policy_vx": source,
                "vx": output, "vy": t * 0, "wz": t * 0}
        result = frequency_metrics(data, "vx", f, 0, 20)
        response = result["command_to_output"]
        self.assertAlmostEqual(response["amplitude_ratio"], 0.8, places=8)
        self.assertAlmostEqual(response["phase_deg"], -30, places=8)
        self.assertAlmostEqual(response["equivalent_delay_ms"], 1000 / 6, places=6)
        self.assertFalse(result["ramp_affected"])

    def test_ramp_distortion_is_reported(self):
        t = np.arange(0, 20, 0.005)
        raw = np.sin(2 * np.pi * 0.5 * t)
        command = np.clip(raw, -0.5, 0.5)
        data = {"time": t, "raw_vx": raw, "cmd_vx": command, "policy_vx": command,
                "vx": command, "vy": t * 0, "wz": t * 0}
        result = frequency_metrics(data, "vx", 0.5, 0, 20)
        self.assertTrue(result["ramp_affected"])
        self.assertAlmostEqual(result["command_to_output"]["amplitude_ratio"], 1)
        self.assertLess(result["raw_to_output"]["amplitude_ratio"], 0.7)

    def test_phase_lead_is_not_clamped_to_zero(self):
        t = np.arange(0, 20, 0.005)
        raw = np.sin(2 * np.pi * 0.5 * t)
        data = {"time": t, "raw_vx": raw, "cmd_vx": raw, "policy_vx": raw,
                "vx": np.sin(2 * np.pi * 0.5 * t + 0.1), "vy": t * 0, "wz": t * 0}
        self.assertLess(frequency_metrics(data, "vx", 0.5, 0, 20)["command_to_output"]["equivalent_delay_ms"], 0)

    def test_non_sine_residual_is_visible(self):
        t = np.arange(0, 20, 0.005)
        signal = np.sin(2 * np.pi * t) + 0.5 * np.sin(6 * np.pi * t)
        result = fit_sine(t, signal, 1)
        self.assertGreater(result["residual_rms"], 0.3)
        self.assertLess(result["r2"], 0.85)

    def test_small_response_phase_is_not_interpreted_as_fast_tracking(self):
        t = np.arange(0, 20, 0.005)
        source = np.sin(2 * np.pi * t)
        data = {"time": t, "raw_vx": source, "cmd_vx": source, "policy_vx": source,
                "vx": source * 0.01, "vy": t * 0, "wz": t * 0}
        result = frequency_metrics(data, "vx", 1, 0, 20)
        self.assertFalse(result["command_to_output"]["phase_interpretable"])

    def test_push_recovery_measures_return_to_baseline(self):
        t = np.arange(0, 5, 0.005)
        deviation = np.where(t >= 2, 0.1 * np.exp(-(t - 2) / 0.2), 0)
        data = {"time": t, "vx": 0.5 + deviation, "vy": t * 0, "wz": t * 0, "tilt": t * 0}
        result = disturbance_metrics(data, [{"start": 1.8, "end": 2, "next_start": 5}], 0.02, 0.03)[0]
        self.assertAlmostEqual(result["recovery_s"], 0.325, places=3)

    def test_nonfinite_and_duplicate_time_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bad.csv"
            for body in ("0,a,policy,0\n1,a,policy,nan\n", "0,a,policy,0\n0,a,policy,1\n"):
                path.write_text("time,stage,state,vx\n" + body)
                with self.assertRaises(ValueError):
                    read_telemetry(path)

    def test_failed_rollout_cannot_receive_dynamic_metrics(self):
        spec = importlib.util.spec_from_file_location("evaluation", Path(__file__).resolve().parents[1] / "eval_ice_dynamic.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as folder:
            result = module.analyze({"kind": "sine", "returncode": 1}, Path(folder), None)
            self.assertFalse(result["completed"])
            self.assertNotIn("frequency_response", result)


if __name__ == "__main__":
    unittest.main()
