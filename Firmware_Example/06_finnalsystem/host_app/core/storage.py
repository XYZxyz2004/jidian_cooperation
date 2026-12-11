"""示教轨迹持久化层：SQLite 轨迹库与 CSV / JSON 导入导出管理。"""
from __future__ import annotations

from contextlib import closing
import csv
import json
import math
import sqlite3
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

from ..config import SQLITE_DB_PATH


@dataclass
class TeachSamplePoint:
    """示教再现（模式三）单个采样时刻数据点。"""

    t: float           # 相对录制起始秒数
    x: float           # 指令位置 X (mm)
    y: float           # 指令位置 Y (mm)
    vx: float          # 速度 Vx (mm/s)
    vy: float          # 速度 Vy (mm/s)
    roll: float = 0.0  # 当时姿态横滚角 (°)
    pitch: float = 0.0 # 当时姿态俯仰角 (°)
    pen_down: bool = True


@dataclass
class TeachRecordSummary:
    rec_id: int
    name: str
    created_at: str
    duration_s: float
    point_count: int
    length_mm: float
    note: str


class TrajectoryRepository:
    """基于 SQLite3 的示教轨迹数据库管理器（符合《方案.txt》2.5 节 SQLite/CSV 存储技术选型）。"""

    def __init__(self, db_path: Path = SQLITE_DB_PATH) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._init_schema()
        self._seed_builtin_demos_if_empty()

    def _connect(self) -> sqlite3.Connection:
        return sqlite3.connect(str(self.db_path))

    def _init_schema(self) -> None:
        with closing(self._connect()) as conn:
            conn.execute(
                """
                CREATE TABLE IF NOT EXISTS teach_trajectories (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    name TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    duration_s REAL NOT NULL,
                    point_count INTEGER NOT NULL,
                    length_mm REAL NOT NULL,
                    note TEXT DEFAULT '',
                    points_json TEXT NOT NULL
                )
                """
            )
            conn.commit()

    def _seed_builtin_demos_if_empty(self) -> None:
        if self.list_records():
            return
        # 预置两条典型示教轨迹，开箱即可直接演示模式三的 0.5x/1x/2x、反向、循环与误差分析
        pts1: list[TeachSamplePoint] = []
        n1 = 240
        for i in range(n1 + 1):
            t = i * 0.03
            ang = 2.0 * math.pi * (i / n1)
            x = 100.0 + 45.0 * math.cos(ang)
            y = 100.0 + 45.0 * math.sin(ang) * math.cos(ang)
            pts1.append(TeachSamplePoint(t=t, x=x, y=y, vx=0.0, vy=0.0))
        self._recompute_velocities(pts1)
        self.save_record("示例示教_双纽线巡检轨迹", pts1, note="内置示例：测试双轴连续加减速复现")

        pts2: list[TeachSamplePoint] = []
        waypoints = [(45, 50), (155, 50), (155, 150), (45, 150), (100, 100)]
        t_cur = 0.0
        for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
            steps = 55
            for k in range(steps):
                u = k / steps
                s = u * u * (3 - 2 * u)
                pts2.append(
                    TeachSamplePoint(
                        t=t_cur,
                        x=x0 + (x1 - x0) * s,
                        y=y0 + (y1 - y0) * s,
                        vx=0.0,
                        vy=0.0,
                    )
                )
                t_cur += 0.03
        pts2.append(TeachSamplePoint(t=t_cur, x=100.0, y=100.0, vx=0.0, vy=0.0))
        self._recompute_velocities(pts2)
        self.save_record("示例示教_点胶折线工序", pts2, note="内置示例：四角点位折线 + 回中心收刀")

    @staticmethod
    def _recompute_velocities(pts: list[TeachSamplePoint]) -> None:
        for a, b in zip(pts, pts[1:]):
            dt = max(1e-3, b.t - a.t)
            a.vx = (b.x - a.x) / dt
            a.vy = (b.y - a.y) / dt
        if pts:
            pts[-1].vx = pts[-1].vy = 0.0

    def save_record(self, name: str, points: Sequence[TeachSamplePoint], note: str = "") -> int:
        if not points:
            raise ValueError("不能保存空的示教轨迹")
        t0 = points[0].t
        norm_pts = [
            TeachSamplePoint(
                t=round(p.t - t0, 4),
                x=round(p.x, 4),
                y=round(p.y, 4),
                vx=round(p.vx, 3),
                vy=round(p.vy, 3),
                roll=round(p.roll, 2),
                pitch=round(p.pitch, 2),
                pen_down=bool(p.pen_down),
            )
            for p in points
        ]
        duration = norm_pts[-1].t if norm_pts else 0.0
        length = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(norm_pts, norm_pts[1:]))
        created = time.strftime("%Y-%m-%d %H:%M:%S")
        payload = json.dumps([asdict(p) for p in norm_pts], ensure_ascii=False)
        with closing(self._connect()) as conn:
            cur = conn.execute(
                """
                INSERT INTO teach_trajectories (name, created_at, duration_s, point_count, length_mm, note, points_json)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (name, created, duration, len(norm_pts), length, note, payload),
            )
            conn.commit()
            return int(cur.lastrowid)

    def list_records(self) -> list[TeachRecordSummary]:
        with closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT id, name, created_at, duration_s, point_count, length_mm, note "
                "FROM teach_trajectories ORDER BY id DESC"
            ).fetchall()
        return [
            TeachRecordSummary(
                rec_id=int(r[0]),
                name=str(r[1]),
                created_at=str(r[2]),
                duration_s=float(r[3]),
                point_count=int(r[4]),
                length_mm=float(r[5]),
                note=str(r[6] or ""),
            )
            for r in rows
        ]

    def load_record(self, rec_id: int) -> tuple[Optional[TeachRecordSummary], list[TeachSamplePoint]]:
        with closing(self._connect()) as conn:
            row = conn.execute(
                "SELECT id, name, created_at, duration_s, point_count, length_mm, note, points_json "
                "FROM teach_trajectories WHERE id = ?",
                (rec_id,),
            ).fetchone()
        if row is None:
            return None, []
        summary = TeachRecordSummary(
            rec_id=int(row[0]),
            name=str(row[1]),
            created_at=str(row[2]),
            duration_s=float(row[3]),
            point_count=int(row[4]),
            length_mm=float(row[5]),
            note=str(row[6] or ""),
        )
        raw_list = json.loads(row[7])
        pts = [TeachSamplePoint(**item) for item in raw_list]
        return summary, pts

    def delete_record(self, rec_id: int) -> None:
        with closing(self._connect()) as conn:
            conn.execute("DELETE FROM teach_trajectories WHERE id = ?", (rec_id,))
            conn.commit()


def export_teach_csv(path: Path | str, points: Iterable[TeachSamplePoint]) -> None:
    fields = ["t", "x", "y", "vx", "vy", "roll", "pitch", "pen_down"]
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for p in points:
            writer.writerow(asdict(p))


def import_teach_csv(path: Path | str) -> list[TeachSamplePoint]:
    out: list[TeachSamplePoint] = []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            out.append(
                TeachSamplePoint(
                    t=float(row["t"]),
                    x=float(row["x"]),
                    y=float(row["y"]),
                    vx=float(row.get("vx", 0.0)),
                    vy=float(row.get("vy", 0.0)),
                    roll=float(row.get("roll", 0.0)),
                    pitch=float(row.get("pitch", 0.0)),
                    pen_down=str(row.get("pen_down", "True")).lower() not in ("0", "false"),
                )
            )
    if out:
        t0 = out[0].t
        for p in out:
            p.t -= t0
    return out
