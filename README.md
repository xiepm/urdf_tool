# urdf_tool

`urdf_tool` 是一个面向机器人 URDF 模型的可视化与分析工具，适合机械臂建模、运动学分析、DH/MDH 坐标系查看、URDF 编辑以及动力学回归代码生成等场景。

是基于开源项目URDFLY进行改造的，感谢URDFLY的项目人员

<p align="center">
  <img src="assets/zongti.png" width="80%" />
</p>

<p align="center">
  <img src="assets/zongti2.png" width="80%" />
</p>

## 项目简介

`urdf_tool` 基于 Python 开发，围绕 URDF（Unified Robot Description Format）模型提供了一套较完整的桌面工具链，主要包括：

- URDF 模型解析与结构查看
- 机器人三维可视化
- 连杆坐标系、DH/MDH 坐标系显示
- URDF 图形化编辑
- DH / MDH 参数提取与查看
- 正运动学、雅可比、逆运动学代码生成
- 动力学基回归代码生成
- 碰撞网格近似与处理

## 主要功能

### 1. URDF 可视化

- 支持 `STL` 和 `OBJ` 网格模型
- 支持透明显示、碰撞网格显示、坐标系显示
- 支持点击连杆高亮
- 支持 DH / MDH 坐标系在图形界面中叠加显示
- 支持通过关节滑条动态调整机器人姿态

![URDF Visualization](assets/keshihua.png)

### 2. DH / MDH 参数工具

- 支持 `Modified DH (MDH)` 与 `Standard DH`
- 支持图形界面查看坐标系
- 支持生成：
  - 正运动学
  - 雅可比矩阵
  - 逆运动学
  - 动力学基回归
- 支持 `Python` / `C++` 两种输出格式切换

![DH Parameters](assets/zuobiao.png)

![FK Example](assets/zuobiao2.png)

### 3. URDF 编辑器

- 可直接打开当前 URDF 文件进行编辑
- 支持搜索
- 支持自动填充 `pi`、`pi/2`、`pi/4`
- 支持修改后回写并刷新可视化结果

![URDF Editor](assets/bianji.png)

### 4. 碰撞网格近似

- 支持对 collision mesh 做凸近似处理
- 可用于碰撞检测、仿真或后续动力学相关流程
- 当前环境下在缺少凸分解后端时，也支持 fallback 模式生成 `_approx` 文件

![Collision Approx](assets/pengzhuang.png)

## 安装

### 运行环境

- Python 3.8 及以上

### 推荐安装方式

为了让第一次使用的用户更容易上手，仓库已经提供了一键安装和启动脚本。

#### Linux / macOS

```bash
bash scripts/setup.sh
bash scripts/run.sh
```

#### Windows

直接双击：

- `scripts\setup_windows.bat`
- `scripts\run_windows.bat`

### 安装依赖

```bash
pip install -r requirements.txt
```

如果你只想手动安装核心依赖，也可以使用：

```bash
pip install numpy sympy pyqt5 vtk anytree transformations trimesh
```

## 使用方法

在项目根目录运行：

```bash
python main.py
```

更推荐先阅读中文快速开始文档：

- [quick_start_zh.md](docs/quick_start_zh.md)
- [user_manual_zh.md](docs/user_manual_zh.md)

## Windows 打包

`urdf_tool` 已补充 Windows 桌面打包方案，可以生成可直接分发的 `exe` 或安装包。

### 推荐方案

推荐使用：

- `PyInstaller one-folder`
- `conda` 独立环境
- `Inno Setup` 安装包

这是 `PyQt5 + VTK` 项目在 Windows 上相对更稳定的方案。

### 推荐构建方式

在 Windows 的 `Anaconda Prompt` 或 `Miniconda Prompt` 中运行：

```bat
build_windows_conda.bat
```

生成的程序目录位于：

```text
dist\urdf_tool\urdf_tool.exe
```

### 生成安装包

如果已经安装 `Inno Setup 6`，可以运行：

```bat
build_windows_conda_installer.bat
```

生成的安装包位于：

```text
dist_installer\urdf_tool-Setup.exe
```

### 备用方案

如果你的 Windows 环境不使用 conda，也可以尝试：

```bat
build_windows.bat
build_windows_installer.bat
```

更详细说明请参考：

- [Windows_Packaging.md](docs/Windows_Packaging.md)

## 项目结构

- `main.py`
  主程序入口，负责界面、模型显示与交互
- `urdf_parser.py`
  URDF 解析、链结构提取、DH/MDH 数据计算
- `urdf_vtk_model.py`
  基于 VTK 的模型显示
- `mdh_dialog.py`
  DH / MDH 参数工具窗口
- `xml_editor.py`
  URDF 图形编辑器
- `decomp_dialog.py`
  碰撞近似参数配置窗口
- `codegen/`
  运动学与动力学代码生成
- `descriptions/`
  示例模型
- `docs/`
  文档说明
- `third_parties/`
  第三方辅助模块

## 文档

更多说明见 `docs/` 目录：

- [quick_start_zh.md](docs/quick_start_zh.md)
- [user_manual_zh.md](docs/user_manual_zh.md)
- [code_reading_guide_zh.md](docs/code_reading_guide_zh.md)
- [MDH_Parameters_Tutorial.md](docs/MDH_Parameters_Tutorial.md)
- [Analytical_IK_Tutorial.md](docs/Analytical_IK_Tutorial.md)
- [Windows_Packaging.md](docs/Windows_Packaging.md)

## 推荐给 GitHub 用户的使用顺序

如果你准备把项目上传到 GitHub，建议让新用户按下面顺序使用：

1. 打开 `README.md`
2. 按操作系统执行安装脚本
3. 阅读 [quick_start_zh.md](docs/quick_start_zh.md)
4. 需要更详细说明时阅读 [user_manual_zh.md](docs/user_manual_zh.md)
5. 再根据需要查看 `docs/` 中的专题文档

## 当前特性与说明

- 支持 `.STL` 与 `.OBJ`
- 当前不支持 URDF 中 mesh 的 `scale`
- 当前主要面向开链机构
- Standard DH 在某些链上可能会自动回退到 URDF 真值计算，以保证结果一致性
- 大体积代码生成时，界面会自动关闭高亮以避免卡顿

## 致谢

- [sympybotics](https://github.com/cdsousa/SymPyBotics/tree/master/sympybotics)
- [urdf_to_dh](https://github.com/mcevoyandy/urdf_to_dh)
- [urdfly](https://github.com/Democratizing-Dexterous/URDFly)
## 联系方式

如果你对二次开发或深入合作感兴趣，欢迎联系：

Email: <xpm0_0@163.com>
