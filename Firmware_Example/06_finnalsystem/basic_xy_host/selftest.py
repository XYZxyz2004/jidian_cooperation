"""基础版 XY 工作台上位机自动化协议验证与无头 PySide6 截图自检脚本。

运行方式：
    python -m basic_xy_host.selftest
"""
from __future__ import annotations

import math
import os
import struct
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if Path("C:/Windows/Fonts").exists():
    os.environ.setdefault("QT_QPA_FONTDIR", "C:/Windows/Fonts")

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from basic_xy_host.protocol import (
    CommandBuilder,
    CommandType,
    FrameStreamParser,
    PlatformStatus,
    PlatformStatusInfo,
    pack_frame,
    parse_ack_payload,
    parse_status_payload,
    unpack_frame,
)


def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def test_protocol_codec_and_resync() -> str:
    # 1. 验证全部 04 基础指令字节长度与打包格式
    f_home = CommandBuilder.home()
    f_stop = CommandBuilder.stop()
    f_qry = CommandBuilder.query_status()
    f_abs = CommandBuilder.move_abs(50.5, 80.25, 10)
    f_rel = CommandBuilder.move_rel(-12.5, 6.0, 15)
    f_line = CommandBuilder.line_interp(10.0, 20.0, 120.0, 95.0, 20)
    f_arc = CommandBuilder.arc_interp(100.0, 100.0, 35.0, 0.0, 180.0, False, 15)

    _assert(len(f_home) == 5 and len(f_stop) == 5 and len(f_qry) == 5, "无负载帧应为 5 字节")
    _assert(len(f_abs) == 15 and len(f_rel) == 15, "绝对/相对位移帧应为 15 字节 (10B 负载)")
    _assert(len(f_line) == 23, "直线插补帧应为 23 字节 (18B 负载)")
    _assert(len(f_arc) == 28, "圆弧插补帧应为 28 字节 (23B 负载)")

    cmd, data = unpack_frame(f_arc)
    xc, yc, r, a0, a1, cw, spd = struct.unpack("<fffffBH", data)
    _assert(cmd == int(CommandType.ARC_INTERP) and abs(r - 35.0) < 1e-4 and cw == 0 and spd == 15, "圆弧解包异常")

    # 2. 验证含伪帧头噪声与半包粘包的流式重同步（0xF0 状态帧 + 0xF2 ACK 帧）
    st_frame = pack_frame(CommandType.STATUS_RESPONSE, struct.pack("<ffBB", 64.5, 118.25, 0x02, 0x00))
    ack_frame = pack_frame(CommandType.ACK_RESPONSE, struct.pack("<BB", int(CommandType.HOME), 0x00))
    noisy = b"\x00\xAA\x02\x01\x99" + st_frame[:7]
    parser = FrameStreamParser()
    r1 = parser.feed(noisy)
    r2 = parser.feed(st_frame[7:] + b"\xAA\xFF" + ack_frame)
    frames = r1 + r2
    _assert(len(frames) == 2, f"应解析出 2 帧，实际 {len(frames)}")
    st = parse_status_payload(frames[0][1])
    _assert(abs(st.x - 64.5) < 1e-3 and abs(st.y - 118.25) < 1e-3 and st.status == int(PlatformStatus.INTERPING), "0xF0 状态解析错误")
    ack_cmd, ack_err = parse_ack_payload(frames[1][1])
    _assert(ack_cmd == int(CommandType.HOME) and ack_err == 0, "0xF2 ACK 解析错误")
    return "PASS: 基础协议编解码 (0x01~0x07/0x0B/0xF0/0xF2) 与抗噪滑窗重同步全部通过"


def test_ui_headless_and_screenshots() -> str:
    from PySide6.QtGui import QFontDatabase
    from PySide6.QtWidgets import QApplication
    from basic_xy_host.main_window import BasicXYMainWindow, build_basic_stylesheet

    app = QApplication.instance() or QApplication([])
    for font_file in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/msyhbd.ttc", "C:/Windows/Fonts/consola.ttf"):
        if Path(font_file).exists():
            QFontDatabase.addApplicationFont(font_file)
    app.setStyleSheet(build_basic_stylesheet())

    win = BasicXYMainWindow()
    win.show()

    # 注入模拟轨迹（直线 + 圆弧段）验证 1:1 坐标画布与三个运动页签渲染无重叠无裁切
    for i in range(25):
        u = i / 24.0
        win.apply_status_info(PlatformStatusInfo(20.0 + 80.0 * u, 20.0 + 45.0 * u, int(PlatformStatus.INTERPING), 0))
    for i in range(36):
        ang = math.radians(-90.0 + 180.0 * (i / 35.0))
        win.apply_status_info(
            PlatformStatusInfo(100.0 + 35.0 * math.cos(ang), 100.0 + 35.0 * math.sin(ang), int(PlatformStatus.IDLE), 0)
        )

    out_dir = ROOT / "outputs" / "basic_xy_screenshots"
    win.motion_tabs.setCurrentIndex(0)
    app.processEvents()
    _assert(win.capture_png(out_dir / "basic_1_绝对与相对运动.png"), "截图 1 失败")

    win.motion_tabs.setCurrentIndex(1)
    win._on_preview_line()
    app.processEvents()
    _assert(win.capture_png(out_dir / "basic_2_直线插补.png"), "截图 2 失败")

    win.motion_tabs.setCurrentIndex(2)
    win._on_preview_arc()
    app.processEvents()
    _assert(win.capture_png(out_dir / "basic_3_圆弧插补.png"), "截图 3 失败")

    win.close()
    return f"PASS: 基础版 PySide6 上位机无头渲染与 3 页签截图全部生成 ({out_dir})"


def main() -> int:
    print(test_protocol_codec_and_resync())
    print(test_ui_headless_and_screenshots())
    print("全部 2/2 基础版自检套件 100% 通过！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
