"""全局配置与工程常量定义。

硬件基准参数依据：
1. 姿态传感器：维特智能 BWT901CL（蓝牙 2.0 SPP / Type-C CH340 有线串口）
   - 官方规格书确认：UART 波特率最小/默认/最大值固定为 115200 bps（不可更改）
   - 回传速率：0.2 ~ 200 Hz（默认 10 Hz，上位机推荐配置 100 Hz）
   - 内置磁力计：QMC5883P，量程 ±2 Gauss (±200 uT)，分辨率 6.67 nT/LSB
2. 下位机工作台：北航机电一体化教学开发板 v1.2 (STM32F407VGT6)
   - 步进驱动：TMC2208/TMC2225，32 细分，步距角 1.8°
   - 传动机构：双滚珠丝杠 XY 十字滑台，导程 4.0 mm/rev（脉冲当量 0.625 um/pulse）
   - 位置检测：开环脉冲计数推算位置 + 4 路接近开关硬限位（无编码器闭环反馈）
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path

APP_TITLE = "智能 XY 工作台姿态交互与运动控制系统 (五模式上位机)"
APP_VERSION = "1.0.0"

# ---------------------------------------------------------------------------
# 目录结构（全部保存在 06_finnalsystem 下）
# ---------------------------------------------------------------------------
PACKAGE_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = PACKAGE_DIR.parent
DOCS_DIR = PROJECT_ROOT / "docs"
OUTPUT_DIR = PROJECT_ROOT / "outputs"
DB_DIR = OUTPUT_DIR / "database"
RECORDS_DIR = OUTPUT_DIR / "records"
SCREENSHOTS_DIR = OUTPUT_DIR / "screenshots"

for _folder in (DOCS_DIR, OUTPUT_DIR, DB_DIR, RECORDS_DIR, SCREENSHOTS_DIR):
    _folder.mkdir(parents=True, exist_ok=True)

SQLITE_DB_PATH = DB_DIR / "trajectories.db"


# ---------------------------------------------------------------------------
# 工作模式枚举（严格对应《方案.txt》第五节推荐的五种工作模式）
# ---------------------------------------------------------------------------
class WorkMode(IntEnum):
    SOMATOSENSORY = 0   # 模式一：体感控制（姿态角控制运动方向与无级调速）
    PRECISION = 1       # 模式二：精密控制（微速比例体感 / 姿态脉冲点动 / 单轴锁定 / 栅格吸附）
    TEACH_PLAYBACK = 2  # 模式三：示教再现（轨迹录制、SQLite/CSV存取、多倍速正反向循环回放、误差分析）
    SMART_DRAWING = 3   # 模式四：智能绘图（空中体感绘图、多图元识别规整、B样条平滑、变换与自动绘制）
    AUTO_PRESET = 4     # 模式五：自动运行（参数化预设轨迹库、G代码子集解析、自动连续/循环执行）


MODE_NAMES: dict[WorkMode, str] = {
    WorkMode.SOMATOSENSORY: "模式一：体感控制",
    WorkMode.PRECISION: "模式二：精密控制",
    WorkMode.TEACH_PLAYBACK: "模式三：示教再现",
    WorkMode.SMART_DRAWING: "模式四：智能绘图",
    WorkMode.AUTO_PRESET: "模式五：自动运行",
}

MODE_SHORT_DESC: dict[WorkMode, str] = {
    WorkMode.SOMATOSENSORY: "姿态倾角映射二维无级速度，含死区防抖、S型加减速与电子围栏保护",
    WorkMode.PRECISION: "亚毫米级低速比例微调、姿态脉冲步进点动、主轴锁定与局部相对零点",
    WorkMode.TEACH_PLAYBACK: "记录人工示教轨迹，支持 0.5x/1x/2x 倍速、反向、循环回放与误差评估",
    WorkMode.SMART_DRAWING: "手持体感绘图，自动识别直线/圆/矩形/椭圆/三角形并做 B 样条平滑绘制",
    WorkMode.AUTO_PRESET: "参数化标准轨迹生成与 G00/G01/G02/G03 脚本解析，自动下发运动序列",
}


# ---------------------------------------------------------------------------
# 传感器与工作台硬件配置
# ---------------------------------------------------------------------------
IMU_FIXED_BAUD = 115200          # BWT901CL 官方固定波特率 115200 bps
IMU_BAUD_OPTIONS = [115200, 9600]
IMU_TARGET_RATE_HZ = 100         # 采样节拍 100 Hz
UI_REFRESH_INTERVAL_MS = 33      # UI 刷新节拍 ~30 FPS
STAGE_CMD_THROTTLE_S = 0.05      # 连续联动指令节流周期 50 ms (20 Hz)


@dataclass
class ElectronicFenceConfig:
    """虚拟电子围栏配置：软边界 + 可选内部矩形禁入区（Keep-out Zone）。"""

    enabled: bool = True
    min_x: float = 5.0
    max_x: float = 195.0
    min_y: float = 5.0
    max_y: float = 195.0
    keepout_enabled: bool = False
    keepout_x0: float = 80.0
    keepout_y0: float = 80.0
    keepout_x1: float = 120.0
    keepout_y1: float = 120.0


@dataclass
class StageMechanicalConfig:
    """双滚珠丝杠 XY 工作台机械与运动学参数。"""

    travel_x_mm: float = 200.0
    travel_y_mm: float = 200.0
    screw_lead_mm: float = 4.0       # 滚珠丝杠导程 4.0 mm/rev
    step_angle_deg: float = 1.8      # 步进电机步距角 1.8°
    microsteps: int = 32             # TMC2208 32 细分
    max_speed_mm_s: float = 60.0     # 上位机最大规划速度 mm/s
    max_accel_mm_s2: float = 400.0   # 最大加速度 mm/s²
    max_jerk_mm_s3: float = 4000.0   # 最大加加速度 mm/s³ (S型曲线)
    home_speed_mm_s: float = 15.0    # 回零速度 mm/s
    interp_step_mm: float = 0.1      # 下位机逐点比较插补步长 mm
    fence: ElectronicFenceConfig = field(default_factory=ElectronicFenceConfig)

    @property
    def pulse_equiv_um(self) -> float:
        """单脉冲理论位移当量（微米/脉冲）。"""
        pulses_per_rev = (360.0 / self.step_angle_deg) * self.microsteps
        return (self.screw_lead_mm * 1000.0) / pulses_per_rev


# ---------------------------------------------------------------------------
# 体感倾角 -> 速度分段映射曲线（严格对应《方案.txt》2.1 节表格）
#   0° ~ 3°   : 0 mm/s (静止死区，防止手部自然抖动误触发)
#   3° ~ 10°  : 0 ~ 15 mm/s (低速精细移动)
#   10° ~ 20° : 15 ~ 35 mm/s (中速移动)
#   20° ~ 30° : 35 ~ 60 mm/s (高速移动)
#   > 30°     : 60 mm/s (限制在最大安全速度)
# ---------------------------------------------------------------------------
DEFAULT_TILT_SPEED_CURVE: list[tuple[float, float]] = [
    (0.0, 0.0),
    (3.0, 0.0),
    (10.0, 15.0),
    (20.0, 35.0),
    (30.0, 60.0),
    (90.0, 60.0),
]


# ---------------------------------------------------------------------------
# 形状识别几何判据阈值（模式四）
# ---------------------------------------------------------------------------
@dataclass
class RecognitionThresholds:
    min_points: int = 20
    min_length_mm: float = 10.0
    line_rms_ratio: float = 0.042
    circle_rms_ratio: float = 0.095
    circle_min_cover_deg: float = 260.0
    circle_max_closure_ratio: float = 0.22
    ellipse_min_axis_ratio: float = 1.15
    ellipse_max_radial_err: float = 0.12
    rect_angle_tol_deg: float = 14.0
    triangle_rdp_ratio: float = 0.055


# ---------------------------------------------------------------------------
# 界面色彩规范（深色工业数控仪表风格）
# ---------------------------------------------------------------------------
class ThemeColors:
    BG_DARK = "#0c1017"
    PANEL = "#141a24"
    PANEL_ALT = "#1b2331"
    BORDER = "#293446"
    TEXT = "#e6edf7"
    TEXT_MUTED = "#8c9bb0"
    PRIMARY = "#2f81f7"
    SUCCESS = "#12b886"
    WARNING = "#f59f00"
    DANGER = "#f03e3e"
    PURPLE = "#9775fa"
    CYAN = "#15aabf"

    GRID_MINOR = "#1b2432"
    GRID_MAJOR = "#2d3b50"
    FENCE_SAFE = "#1c7ed6"
    FENCE_KEEPOUT = "#e03131"

    TRAJ_CMD = "#339af0"
    TRAJ_STAGE = "#fcc419"
    TRAJ_IDEAL = "#20c997"
    TRAJ_RAW = "#5c6b82"

    ROLL = "#ff6b6b"
    PITCH = "#51cf66"
    YAW = "#339af0"


FONT_UI = "Microsoft YaHei UI"
FONT_MONO = "Consolas"
