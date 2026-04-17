# Windows 打包说明

`urdf_tool` 可以打包为 Windows 桌面程序，并直接通过 `urdf_tool.exe` 启动。

## 推荐方案

对于当前这个项目，最稳妥的 Windows 打包方式是：

1. 使用独立的 `conda` 环境构建 `PyInstaller one-folder` 程序
2. 再使用 `Inno Setup` 封装成安装包

这样做的原因：

- `PyQt5 + VTK` 在 `one-folder` 模式下通常比 `one-file` 更稳定
- `conda-forge` 在 Windows 上安装 `PyQt5 + VTK` 往往比 `pip` 更可靠
- 遇到 DLL、Qt 插件或 VTK 依赖问题时更容易排查
- 对最终用户来说仍然可以提供正常的软件安装体验

## 推荐方式：使用 conda 打包

在 Windows 的 `Anaconda Prompt` 或 `Miniconda Prompt` 中运行：

```bat
cd urdf_tool
build_windows_conda.bat
```

构建完成后，程序目录位于：

```text
dist\urdf_tool\urdf_tool.exe
```

## 推荐方式：生成安装包

如果已经安装 `Inno Setup 6`，可以继续运行：

```bat
cd urdf_tool
build_windows_conda_installer.bat
```

安装包输出位置：

```text
dist_installer\urdf_tool-Setup.exe
```

## 备用方式：使用 pip 打包

如果你不使用 conda，也可以尝试普通 Python 环境：

```bat
cd urdf_tool
build_windows.bat
```

生成的程序目录位于：

```text
dist\urdf_tool\urdf_tool.exe
```

## 备用方式：使用 pip 生成安装包

如果已经安装 `Inno Setup 6`，可以运行：

```bat
cd urdf_tool
build_windows_installer.bat
```

安装包输出位置：

```text
dist_installer\urdf_tool-Setup.exe
```

## 手动 conda 构建

```bat
conda env update -f environment-windows.yml --prune
conda activate urdf_tool-build
pyinstaller --noconfirm urdf_tool.spec
```

## 手动 pip 构建

先安装依赖：

```bat
python -m pip install -r requirements.txt
python -m pip install -r requirements-build.txt
```

然后执行：

```bat
pyinstaller --noconfirm urdf_tool.spec
```

## 说明

- 如果目标是 Windows 可执行程序，请务必在 Windows 环境下完成打包
- 如果你的机器上 `pip` 存在 SSL、镜像源或证书问题，优先使用 `conda` 方案
- 分发目录版程序时，请整个复制 `dist\urdf_tool` 文件夹，而不是只拷贝单个 `exe`
- 如果 Windows SmartScreen 首次启动时弹出提示，可以选择信任，或者对程序进行签名

相关文件：

- 安装包脚本：`installer_windows.iss`
- conda 环境文件：`environment-windows.yml`
- PyInstaller 配置：`urdf_tool.spec`
