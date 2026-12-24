"""Offline IMU replay and labelled motion simulation. No Qt or serial connection."""

import argparse
import csv
import sys
from collections import Counter
from pathlib import Path

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from host_app.ink.shapes import (
    NAMES,
    SHAPE_IDS,
    ManualStrokeTracker,
    OneShotTracker,
    recognize,
)
from host_app.ink.xy import MAX_GAP, G, Plane, Settings, calibrate
from host_app.ink.xy_data import read_rows, saved_capture


def calibrated(rows):
    base = calibrate(rows)
    model = Plane(
        base,
        Settings(
            deadband=round(base.threshold, 1),
            gyro_limit=round(base.angular_threshold, 1),
        ),
    )
    model.last = rows[-1, 0]
    return model


def replay(model, rows, *, manual=False):
    """Use explicit simulation boundaries or the legacy detector for unmarked logs."""
    tracker = ManualStrokeTracker() if manual else OneShotTracker(SHAPE_IDS)
    if manual:
        tracker.begin()
    points = []
    accepted = None
    for row in rows:
        p = model.step(row)
        points.append((p.t, p.pen_x, p.pen_y))
        stroke = tracker.feed(p)
        if stroke is not None:
            if accepted is not None:
                raise AssertionError("同一轮重复锁定")
            accepted = stroke
    if manual:
        stroke = tracker.finish()
        if stroke and stroke.result.kind in SHAPE_IDS:
            accepted = stroke
    return accepted, np.asarray(points), tracker


def outcome(group, source, points, accepted, tracker, target="", duration="", size=()):
    result = accepted.result if accepted else None
    detected = result.kind if result else ""
    if not target:
        verdict = "无标签"
    elif target == "negative":
        verdict = "误触发" if detected else "未触发"
    else:
        verdict = "正确" if detected == target else ("错分" if detected else "未锁定")
    reason = ""
    if not result:
        if tracker.drawing:
            reason = "结束时尚未停稳"
        elif tracker.result:
            reason = tracker.result.reason or tracker.result.name
        else:
            reason = "无有效笔画"
    method = ""
    if accepted and isinstance(tracker, ManualStrokeTracker):
        method = "手动整段回算" if accepted.corrected else "手动整段"
    elif accepted:
        method = (
            "短程回算"
            if accepted.corrected
            else ("连续闭环" if accepted.loop else "停笔")
        )
    return {
        "类型": group,
        "记录": source,
        "模拟用时_s": duration,
        "预期": NAMES.get(target, "不应触发" if target else ""),
        "首次锁定": result.name if result else "",
        "锁定依据": method,
        "判定": verdict,
        "原因": reason,
        "样本数": len(points),
        "横向跨度_mm": round(float(np.ptp(points[:, 1])), 2),
        "纵向跨度_mm": round(float(np.ptp(points[:, 2])), 2),
        "笔画起点_s": round(float(accepted.start), 3) if accepted else "",
        "笔画终点_s": round(float(accepted.end), 3) if accepted else "",
        "首尾间距_mm": round(result.gap, 2) if result else "",
        "预期A_mm": size[0] if size else "",
        "预期B_mm": size[1] if len(size) > 1 else "",
        "估计A_mm": round(result.size_a_mm, 2) if result else "",
        "估计B_mm": round(result.size_b_mm, 2) if result and result.size_b_mm else "",
        "A绝对误差_mm": (
            round(abs(result.size_a_mm - size[0]), 2) if size and detected == target else ""
        ),
        "B绝对误差_mm": (
            round(abs(result.size_b_mm - size[1]), 2)
            if len(size) > 1 and detected == target else ""
        ),
    }


def recorded(path):
    rows = read_rows(path)
    if (np.diff(rows[:, 0]) > MAX_GAP).any():
        raise ValueError("采样中断，需分段评估")
    model = saved_capture(path)
    label = ""
    if isinstance(model, Settings):
        # Do not evaluate rest against the samples used for calibration.
        cut = len(rows) // 2
        model, rows = calibrated(rows[:cut]), rows[cut:]
        label = "negative"
    elif model is None:
        # Match the 0.45 s stationary lead-in of legacy CSV playback.
        start = 0
        for i, row in enumerate(rows):
            if row[0] - rows[start, 0] >= 0.45 - 1e-5:
                try:
                    model = calibrated(rows[start : i + 1])
                except ValueError:
                    start = i + 1
                    continue
                rows = rows[i + 1 :]
                break
        if model is None or not len(rows):
            raise ValueError("无有效校准或校准后无数据")
    accepted, points, tracker = replay(model, rows)
    return outcome(
        path.parent.parent.name, path.parent.name, points, accepted, tracker, label
    )


def smooth(u):
    u = np.clip(u, 0, 1)
    return u**3 * (10 - 15 * u + 6 * u**2)


def reference(kind, progress):
    """One lap from rest to rest. Stop briefly at corners, with no added dwell."""
    if kind in ("circle", "eight", "arc"):
        angle = smooth(progress) * (1.5 if kind == "arc" else 2) * np.pi
        y = 48 * np.sin(2 * angle) if kind == "eight" else 80 * (1 - np.cos(angle))
        return np.column_stack((80 * np.sin(angle), y)), (
            80,
        ) if kind == "circle" else ()
    vertices, size = {
        "triangle": ([(0, 0), (160, 0), (80, 80 * np.sqrt(3)), (0, 0)], (160, 160)),
        "square": ([(0, 0), (160, 0), (160, 160), (0, 160), (0, 0)], (160, 160)),
        "rectangle": ([(0, 0), (180, 0), (180, 100), (0, 100), (0, 0)], (180, 100)),
        "right": ([(0, 0), (160, 0), (0, 160), (0, 0)], (160, 160 * np.sqrt(2))),
        "line": ([(0, 0), (160, 0)], ()),
    }[kind]
    legs = np.diff(vertices, axis=0)
    return smooth(progress[:, None] * len(legs) - np.arange(len(legs))) @ legs, size


def simulated(path, *, rotated=False):
    """Inject known XY acceleration into held-out real hand tremor, keeping gyro and tilt."""
    rows = read_rows(path)
    cut = len(rows) // 2
    baseline, residual = rows[:cut], rows[cut:]
    period = calibrate(baseline).period_s
    durations = (3.2, 5.0) if rotated else (2.4, 4.0, 6.0)
    # Keep the reference motion names separate from the expected classifier labels.
    targets = {"square": "rectangle", "right": "triangle"}
    for kind in (*SHAPE_IDS, *targets, "line", "eight", "arc"):
        target = targets.get(kind, kind if kind in SHAPE_IDS else "negative")
        for duration in durations:
            model = calibrated(baseline)
            # Repeat complete, synchronized samples and measured USB arrival jitter.
            offset = len(residual) // 3 if rotated else 0
            index = (np.arange(int((duration + 2.4) / period)) + offset) % len(residual)
            signal = residual[index].copy()
            signal[:, 0] = model.last + np.cumsum(np.diff(rows[cut - 1 :, 0])[index])
            t = np.arange(len(signal)) * period
            xy, size = reference(kind, (t - 0.4) / duration)
            if rotated:
                angle = np.deg2rad(37)
                c, s = np.cos(angle), np.sin(angle)
                xy = xy @ [[c, s], [-s, c]]
            if target in SHAPE_IDS and recognize(xy).kind != target:
                raise AssertionError(f"参考轮廓识别异常 {kind}")
            acceleration = np.gradient(np.gradient(xy, period, axis=0), period, axis=0)
            signal[:, 1:4] += acceleration @ np.asarray(model.base.basis)[:2] / G
            accepted, points, tracker = replay(model, signal, manual=True)
            yield outcome(
                "旋转仿真" if rotated else "仿真",
                f"{path.parent.name}/{kind}",
                points,
                accepted,
                tracker,
                target,
                duration,
                size,
            )


def main():
    parser = argparse.ArgumentParser(description="六轴回放与图形识别仿真，不连接串口")
    parser.add_argument("root", type=Path, help="采集结果目录")
    parser.add_argument("output", type=Path, help="逐条结果 CSV")
    parser.add_argument(
        "--simulate", action="store_true", help="使用静止记录叠加已知动作"
    )
    parser.add_argument(
        "--cross-check",
        action="store_true",
        help="另测旋转 37°、改变噪声起点与画速的动作",
    )
    args = parser.parse_args()
    sources = sorted(args.root.rglob("六轴.csv"))
    if not sources:
        parser.error("未找到六轴.csv")
    if args.output.suffix.lower() != ".csv" or args.output.resolve().is_relative_to(
        args.root.resolve()
    ):
        parser.error("请在采集结果目录外另存 CSV，以免覆盖原始记录")
    results = []
    for path in sources:
        try:
            results.append(recorded(path))
            if (args.simulate or args.cross_check) and isinstance(
                saved_capture(path), Settings
            ):
                if args.simulate:
                    results.extend(simulated(path))
                if args.cross_check:
                    results.extend(simulated(path, rotated=True))
        except (ValueError, OSError, csv.Error) as exc:
            raise SystemExit(f"{path} · {exc}") from exc
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    for group in dict.fromkeys(r["类型"] for r in results):
        subset = [r for r in results if r["类型"] == group]
        print(
            group, len(subset), dict(Counter(r["首次锁定"] or "未锁定" for r in subset))
        )
        if group in ("仿真", "旋转仿真"):
            for target in dict.fromkeys(r["预期"] for r in subset):
                print(
                    target,
                    dict(Counter(r["判定"] for r in subset if r["预期"] == target)),
                )


if __name__ == "__main__":
    main()
