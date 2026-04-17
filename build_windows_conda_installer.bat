@echo off
setlocal

cd /d "%~dp0"

call build_windows_conda.bat
if errorlevel 1 goto :error

echo [5/5] Building installer with Inno Setup...

if exist "%ProgramFiles(x86)%\Inno Setup 6\ISCC.exe" (
    set "ISCC=%ProgramFiles(x86)%\Inno Setup 6\ISCC.exe"
) else if exist "%ProgramFiles%\Inno Setup 6\ISCC.exe" (
    set "ISCC=%ProgramFiles%\Inno Setup 6\ISCC.exe"
) else (
    echo Inno Setup 6 not found.
    echo Please install Inno Setup 6 first: https://jrsoftware.org/isinfo.php
    goto :error
)

"%ISCC%" installer_windows.iss
if errorlevel 1 goto :error

echo.
echo Installer finished.
echo Output file: %~dp0dist_installer\urdf_tool-Setup.exe
exit /b 0

:error
echo.
echo Conda installer build failed. Please review the messages above.
exit /b 1
