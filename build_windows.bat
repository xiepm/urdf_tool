@echo off
setlocal

cd /d "%~dp0"

set "PYTHON_EXE=C:\Users\xpm00\AppData\Local\Programs\Python\Python311\python.exe"
if not exist "%PYTHON_EXE%" set "PYTHON_EXE=python"

set HTTP_PROXY=
set HTTPS_PROXY=
set ALL_PROXY=
set GIT_HTTP_PROXY=
set GIT_HTTPS_PROXY=
set PIP_NO_INDEX=0

echo [1/4] Upgrading pip...
"%PYTHON_EXE%" -m pip install --upgrade pip
if errorlevel 1 goto :error

echo [2/4] Installing runtime dependencies...
"%PYTHON_EXE%" -m pip install -r requirements.txt
if errorlevel 1 goto :error

echo [3/4] Installing build dependencies...
"%PYTHON_EXE%" -m pip install -r requirements-build.txt
if errorlevel 1 goto :error

echo [4/4] Building URDFly.exe with PyInstaller...
"%PYTHON_EXE%" -m PyInstaller --noconfirm URDFly.spec
if errorlevel 1 goto :error

echo.
echo Build finished.
echo Output folder: %~dp0dist\URDFly
echo Launch file : %~dp0dist\URDFly\URDFly.exe
exit /b 0

:error
echo.
echo Build failed. Please review the error log above.
exit /b 1
