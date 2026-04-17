@echo off
setlocal

cd /d "%~dp0"

where conda >nul 2>nul
if errorlevel 1 (
    echo conda not found in PATH.
    echo Please open "Anaconda Prompt" or install Miniconda/Anaconda first.
    goto :error
)

echo [1/4] Creating or updating conda environment...
call conda env update -f environment-windows.yml --prune
if errorlevel 1 goto :error

echo [2/4] Activating conda environment...
call conda activate urdfly-build
if errorlevel 1 goto :error

echo [3/4] Building URDFly.exe with PyInstaller...
pyinstaller --noconfirm URDFly.spec
if errorlevel 1 goto :error

echo [4/4] Build finished.
echo Output folder: %~dp0dist\URDFly
echo Launch file : %~dp0dist\URDFly\URDFly.exe
exit /b 0

:error
echo.
echo Conda build failed. Please review the messages above.
exit /b 1
