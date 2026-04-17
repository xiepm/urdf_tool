# -*- mode: python ; coding: utf-8 -*-

from pathlib import Path

from PyInstaller.utils.hooks import collect_data_files, collect_submodules


ROOT = Path(SPEC).resolve().parent

datas = []
datas += collect_data_files("vtkmodules")
datas += collect_data_files("codegen")
datas += [(str(ROOT / "assets"), "assets")]
datas += [(str(ROOT / "docs"), "docs")]
datas += [(str(ROOT / "descriptions"), "descriptions")]
datas += [(str(ROOT / "third_parties"), "third_parties")]

hiddenimports = []
hiddenimports += collect_submodules("vtkmodules")
hiddenimports += collect_submodules("codegen")


a = Analysis(
    ["main.py"],
    pathex=[str(ROOT)],
    binaries=[],
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="urdf_tool",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=False,
    disable_windowed_traceback=False,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=True,
    upx_exclude=[],
    name="urdf_tool",
)
