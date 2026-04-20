@echo off
setlocal

set ROOT_DIR=%~dp0..
set VENV_DIR=%ROOT_DIR%\.venv

if not exist "%VENV_DIR%" (
    echo 未检测到 .venv，请先运行 scripts\setup_windows.bat
    exit /b 1
)

call "%VENV_DIR%\Scripts\activate.bat"
cd /d "%ROOT_DIR%"
python main.py

endlocal
