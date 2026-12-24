"""Compare original XY estimates with offline replays, without hardware or Qt."""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from host_app.ink.xy import MAX_GAP, Plane
from host_app.ink.xy_data import read_rows, saved_capture


def replay(path, rows, *, tilt=None):
    model = saved_capture(path)
    if not isinstance(model, Plane):
        raise ValueError("缺少可恢复的运动初始状态")
    if tilt is not None:
        model.settings.tilt_assist = tilt
    xy = np.empty((len(rows), 2))
    coast = np.zeros(len(rows), dtype=bool)
    for i, row in enumerate(rows):
        pt = model.step(row)
        xy[i] = pt.pen_x, pt.pen_y
        coast[i] = pt.pen_state == "coasting"
    if not np.isfinite(xy).all():
        raise ValueError("回放轨迹含非有限值")
    return xy, coast


def length(xy):
    return round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 3)


def compare(path):
    rows = read_rows(path)
    t = rows[:, 0]
    if (np.diff(t) > MAX_GAP).any():
        raise ValueError("数据中断，需分段回放")
    with path.with_name("XY里程计.csv").open(encoding="utf-8-sig", newline="") as fp:
        records = list(csv.DictReader(fp))
    if len(records) != len(rows) or not np.allclose(
        [float(r["t_s"]) for r in records], t, atol=1e-6, rtol=0
    ):
        raise ValueError("传感器与里程计采样时间不匹配")
    original = np.array([[float(r["pen_x_mm"]), float(r["pen_y_mm"])] for r in records])
    coast = np.array([r["pen_state"] == "coasting" for r in records])
    current, new_coast = replay(path, rows)
    unassisted, _ = replay(path, rows, tilt=False)
    # Always compare the same time interval, even if the new model never coasts.
    edges = np.flatnonzero(np.diff(np.r_[False, coast, False])).reshape(-1, 2)
    window = [""] * 5
    if len(edges):
        i, j = max(edges, key=lambda pair: t[pair[1] - 1] - t[pair[0]])
        window = [
            round(t[i], 6), round(t[j - 1], 6),
            *(round(float(np.linalg.norm(xy[j - 1] - xy[i])), 3)
              for xy in (original, current, unassisted)),
        ]
    return {
        "记录": path.parent.name,
        "样本数": len(t),
        "时长_s": round(t[-1], 6),
        "原匀速保持点数": int(coast.sum()),
        "回放匀速保持点数": int(new_coast.sum()),
        "原估计路程_mm": length(original),
        "回放估计路程_mm": length(current),
        "关闭倾角辅助估计路程_mm": length(unassisted),
        "回放与原估计最大位置差_mm": round(float(np.linalg.norm(current - original, axis=1).max()), 6),
        "原最长匀速保持起点_s": window[0],
        "原最长匀速保持终点_s": window[1],
        "该段原估计位移_mm": window[2],
        "该段回放估计位移_mm": window[3],
        "该段关闭倾角辅助估计位移_mm": window[4],
    }


def main():
    parser = argparse.ArgumentParser(description="对照实录和回放的 XY 估计值，差值不代表定位误差")
    parser.add_argument("root", type=Path, help="含六轴、XY 里程计和参数的记录目录")
    parser.add_argument("output", type=Path, help="在记录目录外新建 CSV")
    args = parser.parse_args()
    if args.output.suffix.lower() != ".csv" or args.output.resolve().is_relative_to(args.root.resolve()):
        parser.error("请在记录目录外指定 CSV 文件")
    sources = sorted(p for p in args.root.rglob("六轴.csv") if p.with_name("XY里程计.csv").is_file())
    if not sources:
        parser.error("没有成对的六轴和里程计记录")
    results = []
    for path in sources:
        try:
            results.append(compare(path))
        except (OSError, ValueError, KeyError, csv.Error) as exc:
            raise SystemExit(f"{path} · {exc}") from exc
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x", encoding="utf-8-sig", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    print(len(results), "组记录，采样点共", sum(r["样本数"] for r in results))


if __name__ == "__main__":
    main()
