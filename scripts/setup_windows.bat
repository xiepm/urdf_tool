@echo off
setlocal

set ROOT_DIR=%~dp0..
set VENV_DIR=%ROOT_DIR%\.venv

echo ==> 项目目录: %ROOT_DIR%

where python >nul 2>nul
if errorlevel 1 (
    echo 未找到 Python，请先安装 Python 3 并加入 PATH。
    exit /b 1
)

if not exist "%VENV_DIR%" (
    echo ==> 创建虚拟环境 .venv
    python -m venv "%VENV_DIR%"
)

echo ==> 安装依赖
call "%VENV_DIR%\Scripts\activate.bat"
python -m pip install --upgrade pip
python -m pip install -r "%ROOT_DIR%\requirements.txt"

echo.
echo 安装完成。
echo 启动程序请双击:
echo   scripts\run_windows.bat

endlocal

