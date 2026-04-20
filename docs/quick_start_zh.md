# urdf_tool 中文快速开始

本文档面向第一次接触 `urdf_tool` 的用户，目标是帮助你在最短时间内完成：

- 安装 Python 依赖
- 启动程序
- 加载自己的 URDF 模型
- 理解界面中的主要按钮和功能区

如果你希望查看每个功能更详细的说明，请继续阅读 [user_manual_zh.md](./user_manual_zh.md)。

## 1. 环境要求

- 建议 Python `3.9` 到 `3.11`
- 建议操作系统：
  - Ubuntu / Debian / 其他 Linux 发行版
  - Windows 10 / 11
- 显卡驱动和桌面环境需要支持 `PyQt5 + VTK` 的窗口显示

## 2. 最简单的安装方式

### Linux / macOS

在项目根目录执行：

```bash
bash scripts/setup.sh
```

安装完成后执行：

```bash
bash scripts/run.sh
```

### Windows

双击运行：

```text
scripts\setup_windows.bat
```

安装完成后，再双击：

```text
scripts\run_windows.bat
```

## 3. 手动安装方式

如果你不想使用脚本，也可以手动安装：

```bash
python -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
python main.py
```

Windows 下激活虚拟环境的命令通常为：

```bat
.venv\Scripts\activate
pip install --upgrade pip
pip install -r requirements.txt
python main.py
```

## 4. 启动后第一件事做什么

启动程序后，推荐按下面顺序操作：

1. 点击左侧 `Load URDF / 加载 URDF`
2. 选择你的 `.urdf` 文件
3. 在左侧 `模型` 面板确认链结构
4. 在右侧拖动关节滑条，观察三维模型变化
5. 在视图右上角查看末端位姿 `TCP Pose`

## 5. 界面分区说明

### 左侧：模型与功能入口

- `Language / 语言`
  用于切换中英文界面
- `Model / 模型`
  选择运动链、查看链上连杆
- `Quick Start / 快速开始`
  打开 URDF、编辑模型、输入姿态、加载轨迹
- `Analysis / 分析工具`
  打开 DH / MDH 参数工具、DH 转换工具
- `Advanced / 高级功能`
  进行碰撞网格近似等处理
- `View / 视图`
  控制透明度等显示属性
- `Overlays / 叠加显示`
  控制连杆坐标系、DH 坐标系、关节转轴、碰撞网格显示

### 中间：三维视图

- 显示机器人模型
- 支持鼠标旋转、缩放、平移
- 顶部右侧可快速切换坐标系/碰撞/转轴显示
- 右上角可查看末端相对基座的位置与姿态

### 右侧：关节与轨迹

- `Trajectory / 轨迹播放`
  加载 CSV 轨迹并播放
- `Pose / 姿态`
  用滑条调整关节角

## 6. 常见使用流程

### 场景 A：只想看 URDF 模型

1. 启动程序
2. 加载 `.urdf`
3. 在左侧链列表中查看结构
4. 勾选 `Link Frames / 连杆坐标系` 查看每个连杆坐标系

### 场景 B：验证末端姿态

1. 加载模型
2. 选择正确的运动链
3. 调整关节
4. 在右上角 `TCP Pose` 中查看：
   - `X/Y/Z` 位置
   - `RPY / Quaternion / Axis-Angle` 姿态

### 场景 C：导出 DH / IK / FK 代码

1. 先加载模型
2. 在左侧点击 `DH Tools / DH 工具`
3. 在弹出的工具窗口中查看参数
4. 选择需要生成的功能：
   - 正运动学
   - 雅可比
   - 逆运动学
   - 动力学相关代码

## 7. 如果启动失败怎么办

建议按下面顺序排查：

1. 确认 Python 版本是否兼容
2. 确认依赖是否完整安装
3. 在终端中直接运行 `python main.py`，查看错误信息
4. 如果是 VTK / Qt 显示问题，优先检查：
   - 显卡驱动
   - 桌面环境
   - 远程桌面环境是否支持 OpenGL

## 8. 仓库中最重要的文件

- `main.py`
  主界面入口
- `urdf_parser.py`
  URDF 解析、链提取、运动学数据准备
- `mdh_dialog.py`
  DH / MDH 工具窗口
- `xml_editor.py`
  URDF 文本编辑器
- `simplify_mesh.py`
  碰撞网格近似相关逻辑
- `docs/user_manual_zh.md`
  中文详细使用手册

