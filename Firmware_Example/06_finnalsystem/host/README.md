# 上位机开发

下列命令在 `06_finnalsystem` 根目录的 PowerShell 中执行。已验证环境为 Windows x64、Python 3.12。已有可用虚拟环境时可直接运行启动脚本。

## 安装与运行

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r host\requirements.txt
.\host\启动上位机.bat
```

脚本依次查找 `host/.venv`、工程根目录的 `.venv` 和系统 Python，运行 [src/main.py](src/main.py)。不连接 IMU 也可以使用中栏的「直接控制」。操作及接线见[使用说明](../docs/最终版使用说明.md)。

## 源码

- [src/basic_xy_host/](src/basic_xy_host/) 负责平台界面、轨迹预览和串口通信。串口线程独占 J18，按 50 ms 轮询状态，处理指令队列与回执。急停会清除尚未发出的运动命令。
- [control.py](src/basic_xy_host/control.py) 定义运动调度状态、会话、路径任务及准入条件。[control_bar.py](src/basic_xy_host/control_bar.py) 显示调度状态、双轴状态和编号任务。监控区继续显示 F0/F1 及回执。
- [direct_controls.py](src/basic_xy_host/direct_controls.py) 提供软限位、禁区和运动参数配置。运动队列与平台设置共用 [main_window.py](src/basic_xy_host/main_window.py) 的发帧入口。
- [bench.py](src/host_app/ink/bench.py) 管理 IMU 采集状态与手动笔画状态。主画布从起笔开始追加相对起点的笔迹，停笔后保留原图。缩略图和分段复核共用同一串采样点。短程回算独立用于识别与尺寸估计，实时里程计在后台继续更新。整笔或分段复核成功后按轮次提交一个任务。只允许实机结果入队，模拟与 CSV 仅预览。
- [shape_review.py](src/host_app/ink/shape_review.py) 按整笔冻结快照选择起止时间。[tail_prediction.py](src/host_app/ink/tail_prediction.py) 默认开启双端预测。拖动任一起止滑块都会实时重算起点前的紫色虚线和终点后的橙色虚线，窗口和画布范围稳定。第三、四条滑块分别控制起点前和终点后的长度，各为建议值的 0～100%。预测点与实测点分开，仅供预览的虚线不参与识别。复核须人工确认才提交。整笔与复核共用 [shapes.py](src/host_app/ink/shapes.py) 中的闭合轮廓判定。
- [fusion_window.py](src/host_app/ui/fusion_window.py) 和 [stage_workspace.py](src/host_app/ui/stage_workspace.py) 组成三栏工作台，顶栏独立管理 IMU、平台连接和急停。左栏采笔，中栏编辑参数，右栏显示队列、XY 图和双轴状态。标定和实时曲线通过单独的调试窗口查看。
- [drawing_panel.py](src/host_app/ink/drawing_panel.py) 统一保存识别路径、手动路径和绝对/相对点位，最早的待发项在就绪时自动执行。异常暂停后需核实并确认恢复。退出程序会清空内存中的任务和日志。
- [motion_io.py](src/host_app/ink/motion_io.py) 在 IMU 串口线程中读取 `AXIS6`，只发送查询帧 `FF AA 27 24 00`。模式只用于显示、记录。里程计是否融合设备横滚和俯仰角由 `Settings.tilt_assist` 独立控制。
- [src/host_app/config.py](src/host_app/config.py) 定义记录路径。源码版写入 `host/output/records/XY调试/`，便携版写入程序旁的 `records/XY调试/`。

[双向通信协议](../docs/最终版使用说明.md#双向通信协议)定义 J18 字段。[shape_packet.py](src/host_app/ink/shape_packet.py) 把矩形（含正方形）、三角形和圆形的闭合轮廓分解成 [MotionPath](src/basic_xy_host/protocol.py)，和手动线、弧共用 `submit_path`。识别后以玫红虚线叠加标准轮廓，十字标注几何重心。矩形对角线交点、三角形三顶点均值或圆心统一对齐平台中心 (100, 100) mm。按相对于重心的偏移逐点换算多边形顶点，保留原方位和顺序。圆从实际起笔方位按手绘方向走一圈并回到起点。整笔和分段均以首个实测点相对拟合圆心的方向确定起角，前置预测只参与补全轮廓。平移后越界会禁止入队。通过 `0E → F3 v2` 同步会话，`11` 一次提交最多五条记录。首条 `02` 绝对定位到插补起点，后续 `04` 或 `05` 绘制轮廓，各段共用速度和任务号。固件在起点停稳后直接插补，已到位时跳过定位，起点不符返回 `0C`。请配套更新固件。匹配的 `F3` 终态和后续 `F1` 终点核对通过后才放行下一项。独立点位沿用 `02/03`，`submit_move` 在实际派发时计算目标，核对 `F2` 受理和随后 `F1` 的终点与停稳情况。未决任务不自动重发。

## 离线测试与回放

```powershell
.\.venv\Scripts\python.exe -B -m unittest discover -s host/tests -t host
.\host\启动上位机.bat --self-test
```

第一条命令运行全部 Python 测试。第二条以模拟输入检查双端独立调节、矩形顶点规划、圆形识别、上报帧、圆弧预览和平台状态监控，完成后自动退出。两者均不打开硬件串口。

先构建[固件本机测试](../stm32_firmware/README.md#本机测试)后，Python 测试会自动运行 [test_path_interop.py](tests/test_path_interop.py)，将手动和识别路径送入虚拟双轴，逐条核对返回的任务状态与终点。未构建固件本机测试时跳过这一项。

有采集记录时，以下命令会读取各组 `六轴.csv` 和对应参数，在记录目录外生成回放结果。已知起止的仿真使用手动整段识别。未标注起止的历史记录沿用旧版自动识别作对照，交互界面只按按钮或空格划分笔画。请为每次要保留的结果指定不同文件名。

```powershell
.\.venv\Scripts\python.exe -B host\tools\recognition_replay.py host\output\records\XY调试 host\output\replay.csv
```

使用包含 `六轴.csv`、`XY里程计.csv` 和 `参数.json` 的实录复查漂移。以下命令会恢复每段的初始积分状态，比较原轨迹、当前算法回放及关闭倾角辅助后的结果。请指定记录目录外的新文件名。

```powershell
.\.venv\Scripts\python.exe -B host/tools/odometry_replay.py host/output/records/XY调试/最近调试 host/output/回放对照.csv
```

各列的位移在原记录最长的连续「匀速保持」区间内计算。记录没有独立位置测量时，只能比较算法输出，无法计算绝对定位精度。

## 构建便携版

本次构建使用 PySide6-Essentials 6.12.1、NumPy 2.5.5、pyserial 3.5、PyInstaller 6.22.3。打包时需要根目录 `docs/` 下的 `最终版使用说明.md`（含协议）和 `上下位机系统架构与状态机设计说明.md`。

```powershell
.\.venv\Scripts\python.exe -m pip install PyInstaller
.\.venv\Scripts\python.exe host\tools\build_final.py
```

构建脚本更新 `host/output/XY工作台-Windows-x64/`，构建临时目录会自动清理。分发时保留 `XY工作台.exe`、`_internal/` 和 `docs/`，排除个人记录。脚本只更新本机目录。发布新版时，另行将该目录中的可执行文件、运行依赖与文档打入 `发布/XY工作台-Windows-x64.zip`，同时更新配套的 `发布/XY工作台-完整工程源码.zip`。
