# Repository Guidelines

## Project Scope and Architecture

Use `E:\SR\code\cooperation_jidian\Firmware_Example\06_finnalsystem` as the project root for this conversation. Focus changes on this directory.

The system recognizes shapes from IMU trajectories and controls an XY lead-screw stage (XY 丝杆平台).

- **PC host (上位机)** collects IMU data, recognizes the traced shape, and sends drawing commands to the STM32. Operators can also control the stage directly without IMU input. See `host/src/host_app/` for recognition and the PySide6 UI, and `host/src/basic_xy_host/` for stage control and serial communication.
- **STM32 controller (下位机)** receives commands over J18 USB CDC and drives two stepper motors to move the X and Y axes. Application tasks and drivers live in `stm32_firmware/MDK-ARM/App/` and `stm32_firmware/MDK-ARM/Drivers/`.

## Project Resources

- Consult the [WIT Motion IMU documentation](https://wit-motion.yuque.com/wumwnr/docs/syg9sx) for IMU data formats and configuration.
- Find the STM32 board manual and schematics in [Hardware](../../Hardware/) at `E:\SR\code\cooperation_jidian\Hardware`.
- See `docs/` for operating instructions and the J18 protocol. Update both endpoints and the protocol document together when changing frame formats.

## Build and Run

Run these PowerShell commands from the project root to set up and launch the host.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r host\requirements.txt
.\host\启动上位机.bat
```

Open `stm32_firmware/MDK-ARM/XY_Platform_Motion_Control.uvprojx` in Keil µVision with Arm Compiler 6.21 for the STM32F407VETx. Select **Rebuild** and check the build log before flashing.

## Coding Style

Use four spaces in Python, `snake_case` for functions and modules, and `PascalCase` for classes. Match the surrounding C/C++ indentation and naming, such as `SubmitInkShape` in `XYplatform.cpp`. Keep edits to CubeMX-generated files inside `USER CODE` blocks. No repository-wide formatter or linter is configured.

## Testing

Run Python `unittest` discovery and the simulated GUI check without connecting hardware.

```powershell
.\.venv\Scripts\python.exe -B -m unittest discover -s host/tests -t host
.\host\启动上位机.bat --self-test
```

Build and run the native firmware tests with CMake, CTest, and a C++11 compiler.

```powershell
cmake -S stm32_firmware/tests -B stm32_firmware/build/native
cmake --build stm32_firmware/build/native --config Debug
ctest --test-dir stm32_firmware/build/native -C Debug --output-on-failure
```

Add regression cases in `host/tests/test_*.py` or `stm32_firmware/tests/test_*.cpp`. Register new native executables in `stm32_firmware/tests/CMakeLists.txt`. No minimum coverage percentage is configured.

## Commits and Pull Requests

History uses short Chinese or English summaries. Name the affected example and behavior, as in `06 修复圆弧预览`. In pull requests, describe the change, link relevant issues, and list offline and hardware checks separately. Include screenshots for visible UI changes. Keep personal recordings under `host/output/records/` out of commits.
