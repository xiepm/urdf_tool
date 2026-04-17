@echo off
setlocal

cd /d "%~dp0"

echo [1/4] Upgrading pip...
python -m pip install --upgrade pip
if errorlevel 1 goto :error

echo [2/4] Installing runtime dependencies...
python -m pip install -r requirements.txt
if errorlevel 1 goto :error

echo [3/4] Installing build dependencies...
python -m pip install -r requirements-build.txt
if errorlevel 1 goto :error

echo [4/4] Building urdf_tool.exe with PyInstaller...
pyinstaller --noconfirm urdf_tool.spec
if errorlevel 1 goto :error

echo.
echo Build finished.
echo Output folder: %~dp0dist\urdf_tool
echo Launch file : %~dp0dist\urdf_tool\urdf_tool.exe
exit /b 0

:error
echo.
echo Build failed. Please review the error log above.
exit /b 1
