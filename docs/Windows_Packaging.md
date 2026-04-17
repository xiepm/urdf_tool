# Windows Packaging

URDFly can be packaged as a Windows desktop application and launched directly with `URDFly.exe`.

## Recommended Scheme

For this project, the most reliable Windows packaging scheme is:

1. Build a `one-folder` PyInstaller app in a dedicated `conda` environment
2. Wrap that app with an `Inno Setup` installer

Why this is the best choice here:

- `PyQt5 + VTK` is usually more stable in `one-folder` mode than `one-file`
- `conda-forge` is usually more reliable than `pip` for `PyQt5 + VTK` on Windows
- easier to debug missing DLL or plugin issues on Windows
- the final installer still gives end users a normal setup experience
- better success rate for direct launch on another Windows machine

## Best Option: Build on Windows with Conda

Open `Anaconda Prompt` or `Miniconda Prompt`, then run:

```bat
cd URDFly
build_windows_conda.bat
```

After the build finishes, the packaged app will be here:

```text
dist\URDFly\URDFly.exe
```

## Recommended End-User Installer Build with Conda

If you want a normal Windows installer, install Inno Setup 6 first, then run:

```bat
cd URDFly
build_windows_conda_installer.bat
```

The installer will be generated here:

```text
dist_installer\URDFly-Setup.exe
```

## Alternative: Build with pip

Use a regular Windows Python environment, then run:

```bat
cd URDFly
build_windows.bat
```

After the build finishes, the packaged app will be here:

```text
dist\URDFly\URDFly.exe
```

## Alternative Installer Build with pip

If you want a normal Windows installer, install Inno Setup 6 first, then run:

```bat
cd URDFly
build_windows_installer.bat
```

The installer will be generated here:

```text
dist_installer\URDFly-Setup.exe
```

## Manual Conda Build

```bat
conda env update -f environment-windows.yml --prune
conda activate urdfly-build
pyinstaller --noconfirm URDFly.spec
```

## Manual pip Build

Install dependencies:

```bat
python -m pip install -r requirements.txt
python -m pip install -r requirements-build.txt
```

Build:

```bat
pyinstaller --noconfirm URDFly.spec
```

## Notes

- Build on Windows if you want a Windows `.exe`.
- If your Windows machine has SSL or mirror issues with `pip`, use the `conda` build path first.
- The generated app is a folder-style distribution by default, which is usually more stable for PyQt5 + VTK projects.
- Keep the whole `dist\URDFly` folder together when copying to another Windows machine.
- If SmartScreen warns on first launch, choose to trust or sign the executable for distribution.
- Installer script file: `installer_windows.iss`
- Conda environment file: `environment-windows.yml`
