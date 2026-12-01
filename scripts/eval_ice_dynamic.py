#!/usr/bin/env python3
# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Run the native Robocon dynamic benchmark and write a readable Chinese report.

Example: .venv-deploy/bin/python scripts/eval_ice_dynamic.py --build
This evaluates the current deployed policy; it never changes training or YAML.
"""
import argparse
import csv
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

from ice_dynamic_metrics import (
    AXES, disturbance_metrics, frequency_metrics, read_telemetry, stability_metrics, step_metrics,
)

PROJECT = Path(__file__).resolve().parent.parent
LABELS = {"vx": "前后", "vy": "横移", "wz": "转向"}
MODES = {"ramp": "保留斜坡", "direct": "直接给策略"}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def schedules(args, dt):
    cases = []
    modes = ("ramp", "direct") if args.mode == "both" else (args.mode,)
    for mode in modes:
        for axis in args.axes:
            i = AXES.index(axis)
            amplitude = args.step_amplitudes[i]
            if "step" in args.profiles:
                hold = args.step_hold
                ends = [2.0 + j * hold for j in range(6)]
                targets = [0, amplitude, 0, -amplitude, amplitude, 0]
                entries, events = [(0.0, "stand", [0.0] * 3, [0.0] * 3)], []
                for j, target in enumerate(targets[1:]):
                    command = [0.0] * 3
                    command[i] = target
                    entries.append((ends[j], f"step{j + 1}", command, [0.0] * 3))
                    events.append({"start": ends[j], "end": ends[j + 1], "old": targets[j], "target": target})
                entries.append((ends[-1], "end", [0.0] * 3, [0.0] * 3))
                cases.append({"name": f"{mode}_step_{axis}", "mode": mode, "kind": "step",
                              "axis": axis, "duration": ends[-1], "events": events, "entries": entries})
            if "sine" in args.profiles:
                for frequency in args.frequencies:
                    duration = round((2 + (args.cycles + args.discard_cycles) / frequency) / dt) * dt
                    entries = []
                    for tick in range(round(duration / dt) + 1):
                        t = round(tick * dt, 9)
                        command = [0.0] * 3
                        command[i] = args.sine_amplitudes[i] * np.sin(2 * np.pi * frequency * (t - 2)) if t >= 2 else 0.0
                        entries.append((t, "sine" if t >= 2 else "stand", command, [0.0] * 3))
                    cases.append({"name": f"{mode}_sine_{axis}_{frequency:g}Hz", "mode": mode,
                                  "kind": "sine", "axis": axis, "frequency": frequency,
                                  "fit_begin": 2 + args.discard_cycles / frequency,
                                  "duration": duration, "entries": entries})
        if "push" in args.profiles:
            entries = [(0, "stand", [0, 0, 0], [0, 0, 0]), (1, "forward", [0.5, 0, 0], [0, 0, 0])]
            pulses = []
            for j, (axis, sign) in enumerate(((0, 1), (1, 1), (0, -1), (1, -1))):
                start = 4.0 + j * 3
                end = start + 0.2
                force = [0.0] * 3
                force[axis] = sign * args.push_force
                entries.extend([(start, f"push{j + 1}", [0.5, 0, 0], force),
                                (end, f"recover{j + 1}", [0.5, 0, 0], [0, 0, 0])])
                pulses.append({"start": start, "end": end, "next_start": start + 3,
                               "force_world_N": force, "impulse_Ns": sign * args.push_force * 0.2})
            entries.append((16, "end", [0.5, 0, 0], [0, 0, 0]))
            cases.append({"name": f"{mode}_push", "mode": mode, "kind": "push", "axis": "vx",
                          "duration": 16, "pulses": pulses, "entries": entries})
    return cases


def analyze(case, folder, args):
    result = {k: v for k, v in case.items() if k != "entries"}
    result["completed"] = case.get("returncode") == 0
    try:
        data = read_telemetry(folder / "telemetry.csv")
        result["stability"] = stability_metrics(data)
        result["recorded_until_s"] = float(data["time"][-1])
        dt = float(np.median(np.diff(data["time"])))
        if data["time"][-1] < case["duration"] - 1.5 * dt:
            result["completed"] = False
            result["error"] = "轨迹提前结束；动态指标不作为完整测试结果"
        if not result["completed"]:
            result.setdefault("error", "原生仿真失败，见 run.log")
            return result
        if case["kind"] == "step":
            tolerance = args.yaw_tolerance if case["axis"] == "wz" else args.velocity_tolerance
            result["steps"] = step_metrics(data, case["axis"], case["events"], tolerance)
        elif case["kind"] == "sine":
            result["frequency_response"] = frequency_metrics(
                data, case["axis"], case["frequency"], case["fit_begin"], case["duration"])
        else:
            result["disturbances"] = disturbance_metrics(data, case["pulses"], args.velocity_tolerance, args.yaw_tolerance)
    except (ValueError, KeyError, OSError, IndexError) as error:
        result["completed"] = False
        result["error"] = str(error)
    return result


def seconds(value):
    return f"{value:.3f} s" if value is not None else "未达到"


def velocity(value, axis):
    return f"{np.rad2deg(value):.2f} °/s" if axis == "wz" else f"{value:.3f} m/s"


def report(results, manifest, output):
    complete = [r for r in results if r["completed"]]
    stable = [r for r in complete if r["stability"]["policy_active_all_samples"]]
    lines = ["# Robocon 动态基准：稳、准、快", "",
             f"测试时间：{manifest['created_at']}；当前策略 SHA256：`{manifest['files']['policy']['sha256']}`。", "",
             "这份报告评价当前策略，不修改策略、PD 或部署斜坡，也不启动训练。结果来自原生 C++ / FSM / MuJoCo 仿真。", "",
             "## 本次测了什么", "",
             "| 方向 | 阶跃目标幅度 | 正弦目标幅度（围绕零速度） |", "|---|---:|---:|",
             *[f"| {LABELS[a]} | {velocity(manifest['options']['step_amplitudes'][i], a)} | {velocity(manifest['options']['sine_amplitudes'][i], a)} |" for i, a in enumerate(AXES) if a in manifest['options']['axes']], "",
             f"正弦频率：{manifest['options']['frequencies']} Hz；丢弃前 {manifest['options']['discard_cycles']} 周期，分析后 {manifest['options']['cycles']} 周期。阶跃每段观察 {manifest['options']['step_hold']:g} 秒。每个工况重新起立、接管策略。", "",
             "## 先看稳", "",
             f"**完整运行且保持策略状态：{len(stable)}/{len(results)} 组。** 未完成的测试不会被算成通过，也不会用残缺数据计算动态成绩。", ""]
    if stable:
        lines.extend([
            "| 指标 | 本次结果 | 怎么理解 |", "|---|---:|---|",
            f"| 最大机身倾斜 | {max(r['stability']['max_tilt_deg'] for r in stable):.2f}° | 所有完整工况中的最大值，越小通常越稳 |",
            f"| 最低机身高度 | {min(r['stability']['min_height_m'] for r in stable):.3f} m | 与当前站姿一起看，防止低趴蒙混过关 |",
            f"| 力矩接近上限的最大时间占比 | {max(r['stability']['torque_saturation_time_pct'] for r in stable):.2f}% | 某组测试中任一关节达到力矩上限 99% 的采样占比 |",
            f"| 目标被裁剪的最大时间占比 | {max(r['stability']['target_clipping_time_pct'] for r in stable):.2f}% | 某组测试中任一关节目标被限幅的采样占比 |", ""])
    lines.extend([
        "仿真停止条件沿用原生验收：机身高度 ≤0.18 m、倾斜 ≥57.3°、无效控制量，或策略异常退出。它们是保护线，不是高性能达标线。", "",
        "这只是给定地面、模型、指令及有限推力下的稳定性证据；尚未覆盖延迟、低摩擦、载荷等参数扫描，不能据此宣称实机鲁棒性通过。", "",
        "## 再看准和快", "",
        "“保留斜坡”代表完整指令链；“直接给策略”仅用于仿真诊断。所有时间从原始目标改变时开始计。", "",
        "起步/换向达到90%：完成本次目标变化的90%所需时间。停车对应消除90%的原速度。斜坡后90%是策略实际收到的保持指令达到该门槛的时间。", "",
        "进入并保持误差带：进入误差带后直到本段结束均不再越界，且至少保持0.5秒。未达到不等于程序失败。", "",
        f"误差带为 max(变化幅度的5%, 平移 {manifest['options']['velocity_tolerance']:.3f} m/s / 转向 {np.rad2deg(manifest['options']['yaw_tolerance']):.2f} °/s)。稳态误差取每段最后1秒的平均绝对误差；波动宽度为这1秒速度的95%分位减5%分位，越小表示抖动越少。", "",
        "| 模式 | 方向 | 目标变化 | 稳态误差↓ | 稳态波动宽度↓ | 达到90%↓ | 斜坡后90% | 稳定进入误差带↓ | 超调↓ |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|"])
    for r in results:
        for event in r.get("steps", []):
            axis = r["axis"]
            target = f"{velocity(event['old'], axis)} → {velocity(event['target'], axis)}"
            lines.append(f"| {MODES[r['mode']]} | {LABELS[axis]} | {target} | {velocity(event['steady_mae'], axis)} | "
                         f"{velocity(event['steady_90pct_width'], axis)} | {seconds(event['reach_90_s'])} | {seconds(event['command_reach_90_s'])} | "
                         f"{seconds(event['settling_s'])} | {event['overshoot_pct']:.1f}% |")
    lines.extend(["", "### 直行会不会跑偏", "",
                  "以下按每个运动段开始时的方向计算；偏移包含起步/换向过程，不做自动航向或路径修正。", "",
                  "| 模式 | 前后目标 | 本段最大偏航 | 最大横向偏移 |", "|---|---:|---:|---:|"])
    for r in results:
        if r["axis"] == "vx":
            for event in r.get("steps", []):
                if event["target"]:
                    lines.append(f"| {MODES[r['mode']]} | {velocity(event['target'], 'vx')} | "
                                 f"{event['max_heading_change_deg']:.2f}° | {event['max_cross_track_m']:.3f} m |")
    lines.extend(["", "## 连续变化能跟上多少：幅频和相频", "",
                  "跟随幅度100%为幅值一致；小于100%表示动作幅度不足。相位为负表示落后；换算时间是该正弦频率下的等效落后，不是通信或推理延迟。相位仅在±180°内，可能有整周期歧义。", "",
                  "表中以策略实际收到的指令为参考；整机原始目标到速度的结果也保存在 metrics.json。", "",
                  "| 模式 | 方向 | 频率 | 跟随幅度 | 相位 | 等效落后 | 输出正弦拟合度 | 斜坡影响 |",
                  "|---|---|---:|---:|---:|---:|---:|---|"])
    for r in results:
        response = r.get("frequency_response")
        if response:
            v = response["command_to_output"]
            quality = "；幅值太小或波形失真，相位不宜解读" if not v['phase_interpretable'] else ""
            lag = f"{v['equivalent_delay_ms']:.1f} ms" if v['phase_interpretable'] else "不宜解读"
            lines.append(f"| {MODES[r['mode']]} | {LABELS[r['axis']]} | {r['frequency']:g} Hz | "
                         f"{v['amplitude_ratio'] * 100:.1f}% | {v['phase_deg']:.1f}° | {lag} | "
                         f"{v['output_fit_r2'] * 100:.1f}% | {'有' if response['ramp_affected'] else '很小'}{quality} |")
    lines.extend(["", "拟合度低时，单个幅值/相位不足以代表响应，应结合曲线、残差和轴间耦合判断。本报告不由这些闭环曲线推断开环相位裕度，也不从少量频点宣称完整带宽。", "",
                  "## 受推后能否恢复", "",
                  "外力施加于机身，方向采用世界坐标；每次持续0.2秒。恢复指三个速度分量回到推力前0.5秒均值附近，并持续到下一次推力前（至少0.5秒）；不表示回到原路径。", "",
                  "| 模式 | 推力方向与大小 | 推力结束后恢复时间 | 本段最大倾斜 |", "|---|---|---:|---:|"])
    for r in results:
        for pulse in r.get("disturbances", []):
            lines.append(f"| {MODES[r['mode']]} | {pulse['force_world_N']} N | {seconds(pulse['recovery_s'])} | {pulse['max_tilt_deg']:.2f}° |")
    if any("error" in r for r in results):
        lines.extend(["", "## 未完成的测试", ""])
        lines.extend(f"- {r['name']}：{r['error']}；查看 `{r['name']}/run.log`。" for r in results if "error" in r)
    lines.extend(["", "## 文件与复现", "",
                  "- `overview.png`：阶跃三条曲线和连续跟踪幅相图。", "- `metrics.json`：全部数值，含轴间耦合、10–90%变化时间、正弦残差和推理耗时。",
                  "- `manifest.json`：测试配置、策略/场景/程序哈希与运行结果。",
                  "- 每组目录的 `commands.csv` / `telemetry.csv` / `run.log`：输入、原始数据和日志。",
                  "- 仿真推理耗时仅供本机参考；未测量实机传感器、通信和电机延迟。", ""])
    (output / "report.md").write_text("\n".join(lines))


def plot(results, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.family"] = ["Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(3, 3, figsize=(16, 11), constrained_layout=True)
    colors = {"ramp": "#2878b5", "direct": "#e07a25"}
    for row, axis in enumerate(AXES):
        for result in results:
            if result["axis"] != axis or not result["completed"]:
                continue
            color = colors[result["mode"]]
            if result["kind"] == "step":
                data = read_telemetry(output / result["name"] / "telemetry.csv")
                ax = axes[row, 0]
                if result["mode"] == "ramp" or not ax.lines:
                    ax.plot(data["time"], data[f"raw_{axis}"], color="black", lw=1, ls="--", label="原始目标")
                ax.plot(data["time"], data[f"policy_{axis}"], color=color, lw=1, ls=":", label=MODES[result["mode"]] + "：策略输入")
                ax.plot(data["time"], data[axis], color=color, lw=1.2, label=MODES[result["mode"]] + "：实际速度")
        for mode, color in colors.items():
            points = sorted([r for r in results if r["axis"] == axis and r["mode"] == mode and "frequency_response" in r], key=lambda r: r["frequency"])
            if points:
                frequencies = [r["frequency"] for r in points]
                responses = [r["frequency_response"]["command_to_output"] for r in points]
                axes[row, 1].semilogx(frequencies, [v["amplitude_ratio"] * 100 for v in responses], "o-", color=color, label=MODES[mode])
                axes[row, 2].semilogx(frequencies, [v["phase_deg"] for v in responses], "o-", color=color, label=MODES[mode])
        axes[row, 0].set(title=f"{LABELS[axis]}：起步 / 停车 / 换向", xlabel="时间（秒）", ylabel="角速度（rad/s）" if axis == "wz" else "速度（m/s）")
        axes[row, 1].set(title=f"{LABELS[axis]}：跟随幅度", xlabel="指令变化频率（Hz）", ylabel="实际幅度 / 策略输入幅度（%）")
        axes[row, 2].set(title=f"{LABELS[axis]}：相位（小幅响应时谨慎解读）", xlabel="指令变化频率（Hz）", ylabel="相位（度，负值表示落后）")
        axes[row, 1].axhline(100, color="gray", lw=0.7, ls="--")
        axes[row, 2].axhline(0, color="gray", lw=0.7, ls="--")
        for ax in axes[row]:
            ax.grid(alpha=0.25)
            if ax.get_legend_handles_labels()[0]:
                ax.legend(fontsize=7)
    fig.suptitle("Robocon 原生仿真动态基准：稳、准、快（同一策略，斜坡对照）", fontsize=14)
    fig.savefig(output / "overview.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--binary", type=Path, default=PROJECT / "cmake_build/bin/eval_ice_dynamic")
    parser.add_argument("--build", action="store_true")
    parser.add_argument("--analyze-only", action="store_true", help="Regenerate a report from --output/manifest.json")
    parser.add_argument("--mode", choices=("ramp", "direct", "both"), default="both")
    parser.add_argument("--profiles", nargs="+", choices=("step", "sine", "push"), default=["step", "sine", "push"])
    parser.add_argument("--axes", nargs="+", choices=AXES, default=list(AXES))
    parser.add_argument("--frequencies", nargs="+", type=float, default=[0.2, 0.5, 1.0])
    parser.add_argument("--step-amplitudes", nargs=3, type=float, default=[0.5, 0.2, 0.4], metavar=("VX", "VY", "WZ"))
    parser.add_argument("--sine-amplitudes", nargs=3, type=float, default=[0.15, 0.04, 0.12], metavar=("VX", "VY", "WZ"))
    parser.add_argument("--cycles", type=int, default=4)
    parser.add_argument("--discard-cycles", type=int, default=1)
    parser.add_argument("--step-hold", type=float, default=4.0)
    parser.add_argument("--push-force", type=float, default=20.0, help="World-frame base force in N, each pulse lasts 0.2 s")
    parser.add_argument("--velocity-tolerance", type=float, default=0.02, help="Absolute translation error band in m/s")
    parser.add_argument("--yaw-tolerance", type=float, default=0.03, help="Absolute yaw-rate error band in rad/s")
    args = parser.parse_args()
    if args.analyze_only:
        if args.output is None:
            parser.error("--analyze-only requires --output")
        output = args.output.resolve()
        manifest = json.loads((output / "manifest.json").read_text())
        if not manifest.get("cases"):
            parser.error("Manifest has no test cases")
        for name, value in manifest["options"].items():
            setattr(args, name, value)
    else:
        numbers = args.frequencies + args.step_amplitudes + args.sine_amplitudes + [args.step_hold, args.push_force, args.velocity_tolerance, args.yaw_tolerance]
        if not all(np.isfinite(v) and v > 0 for v in numbers):
            parser.error("Amplitudes, frequencies, force, hold and tolerances must be finite and positive")
        if not 2 <= args.cycles <= 20 or not 0 <= args.discard_cycles <= 10:
            parser.error("cycles must be 2..20; discard-cycles must be 0..10")
        if any(f > 5 for f in args.frequencies) or args.step_hold < 1 or args.push_force > 1000:
            parser.error("Frequency <=5 Hz, step-hold >=1 s and push-force <=1000 N required")
        if any(len(values) != len(set(values)) for values in (args.axes, args.profiles, args.frequencies)):
            parser.error("Duplicate axes, profiles or frequencies are not allowed")
        output = (args.output or PROJECT / "logs/robocon_diagnostics" / ("dynamic_" + datetime.now().strftime("%Y%m%d_%H%M%S"))).resolve()
        if output.exists() and (not output.is_dir() or any(output.iterdir())):
            parser.error("Output directory is not empty; choose a new directory or use --analyze-only")
        output.mkdir(parents=True, exist_ok=True)
        base = yaml.safe_load((PROJECT / "policy/ice/robocon/base.yaml").read_text())["ice/robocon"]
        dt = base["dt"]
        cases = schedules(args, dt)
        for case in cases:
            if case["duration"] > 600:
                parser.error("A case exceeds the native 600-second limit; increase frequency or reduce cycles")
            for _, _, command, _ in case["entries"]:
                if any(v < lo or v > hi for v, lo, hi in zip(command, base["command_limits_lower"], base["command_limits_upper"])):
                    parser.error(f"{case['name']}: command outside deployed limits")
            if any(abs(t / dt - round(t / dt)) > 1e-3 for t, *_ in case["entries"]):
                parser.error("Schedule times must align to control dt")
        if args.build:
            with (output / "build.log").open("w") as log:
                subprocess.run(["cmake", "-S", str(PROJECT / "src/rl_sar"), "-B", str(PROJECT / "cmake_build")], stdout=log, stderr=subprocess.STDOUT, check=True)
                subprocess.run(["cmake", "--build", str(PROJECT / "cmake_build"), "--target", "eval_ice_dynamic", "-j2"], stdout=log, stderr=subprocess.STDOUT, check=True)
        if not args.binary.is_file():
            parser.error("Native binary missing; run with --build")
        config_path = PROJECT / "policy/ice/robocon/robot_lab/config.yaml"
        config = yaml.safe_load(config_path.read_text())["ice/robocon/robot_lab"]
        paths = {"policy": config_path.parent / config["model_name"], "policy_config": config_path,
                 "source_metadata": config_path.parent / "source.yaml",
                 "deployment_config": PROJECT / "policy/ice/robocon/base.yaml",
                 "scene": PROJECT / "src/rl_sar_zoo/ice/robocon_description/mjcf/scene.xml",
                 "robot_model": PROJECT / "src/rl_sar_zoo/ice/robocon_description/mjcf/robocon.xml",
                 "binary": args.binary.resolve(),
                 "native_source": PROJECT / "src/rl_sar/tools/eval_ice_dynamic.cpp",
                 "native_harness": PROJECT / "src/rl_sar/test/ice_robocon_rollout.hpp"}
        # Include all XML dependencies, not only scene.xml (which includes the robot).
        scene_dir = paths["scene"].parent
        paths.update({"mjcf_" + str(p.relative_to(scene_dir)): p for p in scene_dir.rglob("*.xml")})
        manifest = {"created_at": datetime.now().astimezone().isoformat(), "options": {
            k: v for k, v in vars(args).items() if k not in ("output", "binary", "build", "analyze_only")},
            "files": {k: {"path": str(p), "sha256": digest(p)} for k, p in paths.items() if p.is_file()},
            "control_dt_s": dt, "policy_dt_s": dt * base["decimation"],
            "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=PROJECT, text=True).strip(),
            "cases": []}
        env = os.environ.copy()
        env.update(OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
        for index, case in enumerate(cases, 1):
            print(f"[{index}/{len(cases)}] {case['name']} ({case['duration']:g}s 仿真)", flush=True)
            folder = output / case["name"]
            folder.mkdir()
            with (folder / "commands.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["time", "stage", "vx", "vy", "wz", "fx", "fy", "fz"])
                writer.writerows((t, stage, *command, *force) for t, stage, command, force in case.pop("entries"))
            with (folder / "run.log").open("w") as log:
                try:
                    process = subprocess.run([str(args.binary.resolve()), "--schedule", str(folder / "commands.csv"),
                                              "--output", str(folder), "--mode", case["mode"]],
                                             stdout=log, stderr=subprocess.STDOUT, env=env, timeout=180)
                    case["returncode"] = process.returncode
                except subprocess.TimeoutExpired:
                    case["returncode"] = -1
                    log.write("\nNative process timed out after 180 seconds\n")
            manifest["cases"].append(case)
            write_json(output / "manifest.json", manifest)
    results = [analyze(case, output / case["name"], args) for case in manifest["cases"]]
    manifest["analysis"] = {
        "created_at": datetime.now().astimezone().isoformat(),
        "scripts": {name: digest(PROJECT / "scripts" / name)
                    for name in ("eval_ice_dynamic.py", "ice_dynamic_metrics.py")},
    }
    write_json(output / "manifest.json", manifest)
    write_json(output / "metrics.json", results)
    report(results, manifest, output)
    plot(results, output)
    completed = sum(r["completed"] for r in results)
    print(f"\n完成 {completed}/{len(results)} 组。报告：{output / 'report.md'}", flush=True)
    print(f"曲线：{output / 'overview.png'}", flush=True)
    return 0 if completed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
