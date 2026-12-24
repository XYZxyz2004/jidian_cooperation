"""Debug captures, timed CSV playback and a synthetic test signal."""

import csv
import json
import math
from collections import deque
from contextlib import ExitStack
from dataclasses import asdict, astuple, replace
from datetime import datetime
from pathlib import Path

import numpy as np

from .xy import MAX_GAP, Baseline, Plane, Settings

HEADER = "t_s,ax_g,ay_g,az_g,gx_deg_s,gy_deg_s,gz_deg_s"
ATTITUDE = ",roll_deg,pitch_deg,yaw_deg,attitude_valid"
RECENT_SECONDS = 60
MAX_REPLAY_ROWS = 300_000


def read_rows(path):
    with Path(path).open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        keys = HEADER.split(",")
        if not reader.fieldnames or not set(keys).issubset(reader.fieldnames):
            raise ValueError("缺少六轴 CSV 表头")
        if len(set(reader.fieldnames)) != len(reader.fieldnames):
            raise ValueError("六轴 CSV 含有重复列名")
        if "attitude_valid" in reader.fieldnames:
            keys = (HEADER + ATTITUDE).split(",")
            if not set(keys).issubset(reader.fieldnames):
                raise ValueError("姿态角列缺失")
        rows = []
        for line, row in enumerate(reader, 2):
            if len(rows) >= MAX_REPLAY_ROWS:
                raise ValueError("单次回放上限为 30 万组")
            if None in row or None in row.values():
                raise ValueError(f"第 {line} 行列数与表头不符")
            try:
                rows.append([float(row[k]) for k in keys])
            except (ValueError, TypeError):
                raise ValueError(f"第 {line} 行存在无效数值") from None
    a = np.asarray(rows)
    if len(a) < 1 or not np.isfinite(a).all() or np.any(a[1:, 0] < a[:-1, 0]):
        raise ValueError("采样不足、时间倒退或存在无效数据")
    if np.any(np.abs(a[:, 1:4]) > 16) or np.any(np.abs(a[:, 4:7]) > 2000):
        raise ValueError("加速度或角速度超量程，请核对单位")
    if a.shape[1] == 11 and (
        np.any(np.abs(a[:, 7:10]) > 180) or not np.isin(a[:, 10], [0, 1]).all()
    ):
        raise ValueError("姿态角或有效标志异常")
    with np.errstate(over="ignore"):
        a[:, 0] -= a[0, 0]
    if not np.isfinite(a[:, 0]).all():
        raise ValueError("采样时间跨度超出可表示范围")
    return a


def demo(*, circle=False):
    t = np.arange(0, 20, 0.01)
    u = np.clip((t - 5.5) / (1.2 if circle else 4.5), 0, 1)
    phase = u**3 * (10 - 15 * u + 6 * u**2)
    angle = 2 * np.pi * phase
    y = 80 * (1 - np.cos(angle)) if circle else 34 * np.sin(2 * angle)
    xy = np.column_stack((80 * np.sin(angle), y))
    acc = np.gradient(np.gradient(xy, 0.01, axis=0), 0.01, axis=0) / 9806.65
    rng = np.random.default_rng(18)
    g = np.column_stack((acc, np.ones(len(t)))) + rng.normal(0, 0.00045, (len(t), 3))
    gyro = rng.normal(0, 0.06, (len(t), 3)) + [0.15, -0.10, 0.06]
    return np.column_stack((t, g, gyro))


def _capture_path(root, kind):
    return Path(root) / kind / datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def folder_for(root, kind):
    folder = _capture_path(root, kind)
    folder.mkdir(parents=True)
    return folder


def write_meta(folder, source, base, settings, **extra):
    meta = dict(
        source=source, baseline=asdict(base), settings=asdict(settings), **extra
    )
    (folder / "参数.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8"
    )


def save_baseline(root, source, rows, base, cfg, trace, *, imu_mode=None):
    path = folder_for(root, "静止校准")
    a = np.array(rows, dtype=float, copy=True)
    a[:, 0] -= a[0, 0]
    np.savetxt(
        path / "六轴.csv",
        a,
        fmt="%.9f",
        header=HEADER + (ATTITUDE if a.shape[1] == 11 else ""),
        delimiter=",",
        comments="",
    )
    np.savetxt(
        path / "静止误差.csv",
        trace,
        fmt="%.8f",
        delimiter=",",
        comments="",
        header="t_s,x_mg,y_mg,free_x_mm,free_y_mm,adjusted_x_mm,adjusted_y_mm,ax_mm_s2,ay_mm_s2",
    )
    write_meta(
        path,
        source,
        base,
        cfg,
        imu_mode=imu_mode,
        peak_free_mm=float(np.linalg.norm(trace[:, 3:5], axis=1).max()),
        peak_adjusted_mm=float(np.linalg.norm(trace[:, 5:7], axis=1).max()),
    )
    return path


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _check_pose(matrix):
    pose = np.asarray(matrix, dtype=float)
    if (
        pose.shape != (3, 3)
        or not np.isfinite(pose).all()
        or np.max(np.abs(pose)) > 1.001
        or not np.allclose(pose @ pose.T, np.eye(3), atol=1e-4)
        or np.linalg.det(pose) <= 0
    ):
        raise ValueError("记录的姿态矩阵无效")


def _check_snapshot(base, state):
    # Plane.restore compares pose.shape with the baseline. Both can be wrong
    # in the same way, so check the absolute dimensions before starting Qt replay.
    _check_pose(base.basis)
    _check_pose(state["pose"])
    for vector, length in ((base.gyro_bias, 3), (base.noise, 2), (base.gyro_noise, 3)):
        a = np.asarray(vector)
        if (
            a.shape != (length,)
            or a.dtype.kind not in "iuf"
            or not np.isfinite(a).all()
        ):
            raise ValueError("记录的静止基准向量无效")
    if (
        type(base.count) is not int
        or base.count < 2
        or not _finite(base.duration)
        or base.duration <= 0
        or not _finite(base.gravity_g)
        or base.gravity_g <= 0
        or not _finite(base.threshold)
        or not _finite(base.angular_threshold)
        or (
            base.period_s is not None
            and (not _finite(base.period_s) or base.period_s <= 0)
        )
    ):
        raise ValueError("记录的静止参数无效")
    for key in (
        "distance",
        "quiet",
        "onset",
        "travel_deg",
        "peak_mg",
        "peak_speed",
        "stable_time",
    ):
        value = state.get(key, 0)
        if not _finite(value) or value < 0:
            raise ValueError("记录的积分参数无效")
    if state.get("stroke_age") is not None and not _finite(state["stroke_age"]):
        raise ValueError("记录的运动时长无效")
    if any(
        key in state and type(state[key]) is not bool for key in ("locked", "cruising")
    ):
        raise ValueError("记录的运动状态无效")


def saved_capture(path):
    meta_path = Path(path).with_name("参数.json")
    if Path(path).name != "六轴.csv" or not meta_path.is_file():
        return None
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8-sig"))
        if not isinstance(meta, dict):
            raise TypeError("记录参数应为对象")
        if "initial" not in meta and "peak_adjusted_mm" not in meta:
            return None
        cfg = Settings(**meta["settings"])
        limits = {
            "trim_x": (-50, 50),
            "trim_y": (-50, 50),
            "deadband": (0, 50),
            "gyro_limit": (0.1, 30),
            "hold": (0.05, 2),
            "cutoff": (0, 45),
        }
        for key, (low, high) in limits.items():
            value = getattr(cfg, key)
            if type(value) not in (int, float) or not low <= value <= high:
                raise ValueError("超出调参范围")
        if type(cfg.zupt) is not bool:
            raise ValueError("零速修正设置无效")
        if type(cfg.tilt_assist) is not bool:
            raise ValueError("设备倾角辅助设置无效")
        if "initial" not in meta:
            return cfg
        base = Baseline(**meta["baseline"])
        _check_snapshot(base, meta["initial"])
        # Legacy snapshots can omit the live bias. The integrator updates
        # the baseline copy in place even if JSON encoded all three as ints.
        base.gyro_bias = [float(v) for v in base.gyro_bias]
        if base.tilt_offset is not None:
            offset = np.asarray(base.tilt_offset, dtype=float)
            if (
                offset.shape != (3,)
                or not np.isfinite(offset).all()
                or np.linalg.norm(offset) > 0.05
            ):
                raise ValueError("设备倾角补偿值无效")
            base.tilt_offset = offset.tolist()
        engine = Plane(base, cfg)
        engine.last = -float(meta["first_dt"])
        engine.restore(meta["initial"])
        if (
            not 0 <= -engine.last <= MAX_GAP
            or engine.bias.shape != (3,)
            or not np.isfinite(engine.bias).all()
        ):
            raise ValueError("记录时间或偏置无效")
        return engine
    except (
        TypeError,
        AttributeError,
        KeyError,
        ValueError,
        OverflowError,
        RecursionError,
    ) as exc:
        raise ValueError("记录参数文件不完整或无效") from exc


class Recorder:
    def __init__(self, root, source, engine, kind="XY记录", *, imu_mode=None):
        self.folder = _capture_path(root, kind)
        self.folder.parent.mkdir(parents=True, exist_ok=True)
        self._files = ExitStack()
        self._closed = False
        self.start = None
        self.count = 0
        self.pending = deque()
        self.meta = source, engine.base, replace(engine.settings)
        self.imu_mode = imu_mode
        self.initial = engine.snapshot()
        self.last = engine.last

    def _open(self, row):
        # A start/stop between two samples must not leave an empty capture.
        self.folder.mkdir()
        with ExitStack() as files:
            self.raw = files.enter_context(
                (self.folder / "六轴.csv").open("x", encoding="utf8", newline="")
            )
            self.xy = files.enter_context(
                (self.folder / "XY里程计.csv").open("x", encoding="utf8", newline="")
            )
            self.xy.write(
                "t_s,x_mm,y_mm,vx_mm_s,vy_mm_s,ax_mm_s2,ay_mm_s2,x_mg,y_mg,gyro_deg_s,still,"
                "live_x_mm,live_y_mm,live_vx_mm_s,live_vy_mm_s,"
                "rel_x_mm,rel_y_mm,rel_vx_mm_s,rel_vy_mm_s,rel_ax_mm_s2,rel_ay_mm_s2,"
                "pen_x_mm,pen_y_mm,pen_vx_mm_s,pen_vy_mm_s,pen_ax_mm_s2,pen_ay_mm_s2,"
                "sample_dt_s,clock_lag_s,pen_state,pen_age_s\n"
            )
            self.sensor = csv.writer(self.raw)
            self.path = csv.writer(self.xy)
            self.raw.write(HEADER + (ATTITUDE if len(row) == 11 else "") + "\n")
            write_meta(
                self.folder,
                *self.meta,
                imu_mode=self.imu_mode,
                initial=self.initial,
                first_dt=float(row[0] - self.last) if self.last is not None else 0.0,
            )
            self._files = files.pop_all()
        self.start = row[0]

    def append(self, row, point):
        if self._closed:
            raise ValueError("记录已关闭")
        if self.start is None:
            self._open(row)
        t = row[0] - self.start
        self.sensor.writerow((t, *row[1:]))
        # Keep the mutable part of the path until the stop constraint is applied.
        self.pending.append(point)
        if point.still or not self.meta[2].zupt or len(self.pending) > 6000:
            self.flush_points()
        self.count += 1
        if self.count % 100 == 0:
            self.raw.flush()
            self.xy.flush()

    def flush_points(self):
        while self.pending:
            point = self.pending[0]
            self.path.writerow((point.t - self.start, *astuple(point)[1:]))
            self.pending.popleft()

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            self.flush_points()
        finally:
            self._files.close()


class Recent:
    """Keep short replayable blocks, with the state just before each block."""

    def __init__(self):
        self.blocks = deque()

    def add(self, engine, row):
        t = row[0]
        if not self.blocks or t - self.blocks[-1][0] >= 1:
            self.blocks.append(
                (t, engine.last, engine.snapshot(), replace(engine.settings), [])
            )
        while len(self.blocks) > 1 and t - self.blocks[1][0] >= RECENT_SECONDS:
            self.blocks.popleft()
        return self.blocks[-1][-1]

    def save(self, root, source, base, *, imu_mode=None):
        if not self.blocks:
            return
        _, last, initial, cfg, _ = self.blocks[0]
        start = Plane(base, cfg)
        start.last = last
        start.restore(initial)
        rec = Recorder(root, source, start, "最近调试", imu_mode=imu_mode)
        try:
            for *_, rows in self.blocks:
                for row, point in rows:
                    rec.append(row, point)
        finally:
            rec.close()
        self.blocks.clear()
        return rec.folder
