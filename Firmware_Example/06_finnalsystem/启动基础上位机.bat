@echo off
setlocal
cd /d "%~dp0"
set "PYTHONUTF8=1"

echo ============================================================
echo   Basic XY Platform Motion Control Host App (PySide6)
echo ============================================================

set "PY_EXE="
for %%P in (python "E:\miniconda3\python.exe" "C:\Python314\python.exe") do (
    if not defined PY_EXE (
        %%P -c "import PySide6, serial" >nul 2>&1
        if not errorlevel 1 set "PY_EXE=%%P"
    )
)

if not defined PY_EXE (
    echo [ERROR] No Python environment with PySide6 + pyserial found.
    echo Please run: pip install PySide6 pyserial
    pause
    exit /b 1
)

echo [INFO] Launching basic_xy_host with %PY_EXE% ...
%PY_EXE% -m basic_xy_host.main
if errorlevel 1 (
    echo.
    echo [ERROR] Application exited with error code %errorlevel%.
    pause
    exit /b %errorlevel%
)
endlocal
