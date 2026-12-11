@echo off
setlocal
cd /d "%~dp0"
set "PYTHONUTF8=1"

echo ============================================================
echo   Smart XY Stage 5-Mode Host App (BWT901CL + STM32)
echo ============================================================

set "PY_EXE="
for %%P in (python "E:\miniconda3\python.exe" "C:\Python314\python.exe") do (
    if not defined PY_EXE (
        %%P -c "import PySide6, serial, numpy" >nul 2>&1
        if not errorlevel 1 set "PY_EXE=%%P"
    )
)

if not defined PY_EXE (
    echo [ERROR] No Python environment with PySide6 + pyserial + numpy found.
    echo Please run: pip install -r requirements.txt
    pause
    exit /b 1
)

echo [INFO] Launching with %PY_EXE% ...
%PY_EXE% main.py
if errorlevel 1 (
    echo.
    echo [ERROR] Application exited with error code %errorlevel%.
    pause
    exit /b %errorlevel%
)
endlocal
