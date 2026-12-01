# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Numerical metrics for the native ICE dynamic benchmark (all values in SI).

Closed-loop command tracking only: these estimates are not open-loop stability
margins. A negative equivalent phase delay is retained rather than clamped.
"""
import csv
from pathlib import Path

import numpy as np

AXES = ("vx", "vy", "wz")


def read_telemetry(path):
    with Path(path).open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("Telemetry is empty")
    if not {"time", "stage", "state"}.issubset(rows[0]):
        raise ValueError("Telemetry requires time, stage and state columns")
    data = {}
    for name in rows[0]:
        if name not in ("stage", "state"):
            data[name] = np.array([float(row[name]) for row in rows])
            if not np.isfinite(data[name]).all():
                raise ValueError(f"Non-finite telemetry: {name}")
    data["stage"] = np.array([row["stage"] for row in rows])
    data["state"] = np.array([row["state"] for row in rows])
    if len(rows) < 2 or np.any(np.diff(data["time"]) <= 0):
        raise ValueError("Telemetry times must increase")
    return data


def first_crossing(time, signal, level, direction):
    indices = np.flatnonzero(direction * (signal - level) >= 0)
    if not len(indices):
        return None
    i = indices[0]
    if i == 0:
        return float(time[0])
    weight = (level - signal[i - 1]) / (signal[i] - signal[i - 1])
    return float(time[i - 1] + weight * (time[i] - time[i - 1]))


def settling_time(time, error, tolerance, hold=0.5):
    """Last entry into tolerance; require at least hold seconds until record end."""
    outside = np.flatnonzero(np.abs(error) > tolerance)
    i = int(outside[-1] + 1) if len(outside) else 0
    if i >= len(time) or time[-1] - time[i] < hold - 1e-6:
        return None
    return float(time[i])


def step_metrics(data, axis, events, absolute_tolerance):
    t, output = data["time"], data[axis]
    results = []
    for event in events:
        start, end, old, target = (event[k] for k in ("start", "end", "old", "target"))
        mask = (t >= start - 1e-6) & (t < end - 1e-6)
        relative, y = t[mask] - start, output[mask]
        if len(y) < 2:
            continue
        delta = target - old
        direction = np.sign(delta)
        tolerance = max(absolute_tolerance, 0.05 * abs(delta))
        first10 = first_crossing(relative, y, old + 0.1 * delta, direction)
        first90 = first_crossing(relative, y, old + 0.9 * delta, direction)
        command90 = first_crossing(relative, data[f"policy_{axis}"][mask], old + 0.9 * delta, direction)
        steady = relative >= end - start - 1.0 - 1e-6
        others = {}
        for other in AXES:
            if other != axis:
                others[other] = float(np.sqrt(np.mean(data[other][mask] ** 2)))
        yaw = np.unwrap(data["yaw"][mask])
        yaw_change = yaw - yaw[0]
        position = np.stack([data["x"][mask], data["y"][mask]], axis=1)
        displacement = position - position[0]
        # Cross-track is only meaningful for pure forward/reverse segments.
        cross_track = -np.sin(yaw[0]) * displacement[:, 0] + np.cos(yaw[0]) * displacement[:, 1]
        results.append({
            **event, "tolerance": tolerance,
            "reach_90_s": first90, "command_reach_90_s": command90,
            "rise_10_90_s": first90 - first10 if first90 is not None and first10 is not None else None,
            "settling_s": settling_time(relative, y - target, tolerance),
            "overshoot_pct": float(max(0, np.max(direction * (y - target))) / abs(delta) * 100),
            "steady_bias": float(np.mean(y[steady] - target)),
            "steady_mae": float(np.mean(np.abs(y[steady] - target))),
            "steady_mean": float(np.mean(y[steady])),
            "steady_std": float(np.std(y[steady])),
            "steady_90pct_width": float(np.percentile(y[steady], 95) - np.percentile(y[steady], 5)),
            "cross_axis_rms": others,
            "max_heading_change_deg": float(np.rad2deg(np.max(np.abs(yaw_change)))) if axis == "vx" else None,
            "max_cross_track_m": float(np.max(np.abs(cross_track))) if axis == "vx" else None,
        })
    return results


def fit_sine(time, signal, frequency):
    omega = 2 * np.pi * frequency
    # Fit DC and linear drift too; drift must not masquerade as the fundamental.
    design = np.column_stack((np.sin(omega * time), np.cos(omega * time), np.ones(len(time)), time - time.mean()))
    coefficients = np.linalg.lstsq(design, signal, rcond=None)[0]
    fitted = design @ coefficients
    rms_residual = float(np.sqrt(np.mean((signal - fitted) ** 2)))
    variance = float(np.sum((signal - signal.mean()) ** 2))
    return {"amplitude": float(np.hypot(*coefficients[:2])),
            "phase": float(np.arctan2(coefficients[1], coefficients[0])),
            "r2": float(1 - np.sum((signal - fitted) ** 2) / variance) if variance > 1e-15 else 0.0,
            "residual_rms": rms_residual}


def frequency_metrics(data, axis, frequency, begin, end):
    mask = (data["time"] >= begin - 1e-6) & (data["time"] < end - 1e-6)
    time = data["time"][mask]
    if len(time) < 20 or time[-1] - time[0] < 1 / frequency:
        raise ValueError("Insufficient sine data")
    signals = {name: data[key][mask] for name, key in
               (("raw", f"raw_{axis}"), ("command", f"policy_{axis}"), ("output", axis))}
    fits = {name: fit_sine(time, value, frequency) for name, value in signals.items()}
    result = {}
    for name in ("raw", "command"):
        source, output = fits[name], fits["output"]
        if source["amplitude"] < 1e-6:
            raise ValueError("Sine input amplitude too small")
        # Principal phase [-180,180); equivalent delay is ambiguous by whole cycles.
        phase = (output["phase"] - source["phase"] + np.pi) % (2 * np.pi) - np.pi
        gain = output["amplitude"] / source["amplitude"]
        interpretable = source["r2"] >= 0.95 and output["r2"] >= 0.8 and gain >= 0.2
        result[name + "_to_output"] = {
            "amplitude_ratio": gain, "gain_db": float(20 * np.log10(max(gain, 1e-15))),
            "phase_deg": float(np.rad2deg(phase)),
            "equivalent_delay_ms": float(-phase / (2 * np.pi * frequency) * 1000),
            "rmse": float(np.sqrt(np.mean((signals["output"] - signals[name]) ** 2))),
            "input_fit_r2": source["r2"], "output_fit_r2": output["r2"],
            "phase_interpretable": interpretable,
        }
    raw_control = data[f"raw_{axis}"][mask] - data[f"cmd_{axis}"][mask]
    amplitude = fits["raw"]["amplitude"]
    distortion = float(np.sqrt(np.mean(raw_control ** 2)) / amplitude)
    result.update(frequency_hz=frequency, fits=fits,
                  ramp_difference_fraction=float(np.mean(np.abs(raw_control) > max(1e-5, amplitude * 0.01))),
                  ramp_difference_normalized_rms=distortion,
                  ramp_affected=distortion > 0.01,
                  cross_axis_rms={a: float(np.sqrt(np.mean(data[a][mask] ** 2))) for a in AXES if a != axis})
    return result


def stability_metrics(data):
    policy = data["policy_step"] > 0
    return {
        "duration_s": float(data["time"][-1] - data["time"][0]),
        "min_height_m": float(data["height"].min()),
        "max_tilt_deg": float(np.rad2deg(data["tilt"].max())),
        "roll_rms_deg": float(np.rad2deg(np.sqrt(np.mean(data["roll"] ** 2)))),
        "pitch_rms_deg": float(np.rad2deg(np.sqrt(np.mean(data["pitch"] ** 2)))),
        "torque_saturation_time_pct": float(np.mean(data["torque_saturated_joints"] > 0) * 100),
        "target_clipping_time_pct": float(np.mean(data["target_clipped_joints"] > 0) * 100),
        "policy_active_all_samples": bool(np.all(data["state"] == "RLFSMStateRLLocomotion")),
        "inference_p50_ms": float(np.percentile(data["inference_us"][policy], 50) / 1000),
        "inference_p95_ms": float(np.percentile(data["inference_us"][policy], 95) / 1000),
    }


def disturbance_metrics(data, pulses, velocity_tolerance, yaw_tolerance):
    results = []
    for pulse in pulses:
        start, end, next_start = pulse["start"], pulse["end"], pulse["next_start"]
        baseline = (data["time"] >= start - 0.5) & (data["time"] < start - 1e-6)
        after = (data["time"] >= end - 1e-6) & (data["time"] < next_start - 1e-6)
        peak = (data["time"] >= start - 1e-6) & (data["time"] < next_start - 1e-6)
        if not baseline.any() or not after.any():
            continue
        normalized, max_change = [], {}
        for axis in AXES:
            # Recovery means back near the pre-push operating state, not that
            # pre-existing tracking bias has disappeared.
            reference = float(np.mean(data[axis][baseline]))
            tolerance = yaw_tolerance if axis == "wz" else velocity_tolerance
            normalized.append((data[axis][after] - reference) / tolerance)
            max_change[axis] = float(np.max(np.abs(data[axis][peak] - reference)))
        error = np.max(np.abs(normalized), axis=0)
        recovery = settling_time(data["time"][after] - end, error, 1.0)
        results.append({**pulse, "recovery_s": recovery, "max_velocity_change": max_change,
                        "max_tilt_deg": float(np.rad2deg(data["tilt"][peak].max()))})
    return results
