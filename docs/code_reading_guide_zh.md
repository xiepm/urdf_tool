# urdf_tool 代码阅读说明

本文档用于帮助后续维护者快速理解仓库结构和主流程，适合作为工程交接时的阅读入口。

## 1. 程序入口在哪里

主程序入口在：

- [main.py](/home/xpm/projects/urdfdemo/URDFly/main.py:2742)

入口函数：

- `main()`

它负责：

1. 创建 `QApplication`
2. 创建主窗口 `URDFViewer`
3. 显示主窗口并进入 Qt 事件循环

## 2. 主流程是什么

整体主流程如下：

1. 用户启动程序
2. `URDFViewer` 初始化界面
3. 用户加载 URDF
4. `URDFParser` 解析模型
5. 主窗口创建 VTK 模型对象并渲染
6. 用户通过链选择、关节滑条、轨迹播放等功能更新姿态
7. 主窗口实时刷新：
   - 三维模型
   - 坐标系叠加
   - 末端位姿

## 3. 每个核心函数之间如何调用

### 主窗口相关

- `main()`
  调用 `URDFViewer()`

- `URDFViewer.__init__()`
  调用 `init_ui()`

- `URDFViewer.init_ui()`
  创建所有界面控件，并连接按钮、滑条和菜单信号

- `URDFViewer.load_urdf_file()`
  是加载模型的核心入口，会调用：
  - `URDFParser(...)`
  - `parser.get_robot_info()`
  - `parser.get_chain_info()`
  - `create_joint_sliders()`
  - `populate_chain_tree()`

- `URDFViewer.update_model_with_joint_angles()`
  是姿态刷新主链路，会调用：
  - `URDFParser(...).get_robot_info(qs=...)`
  - `create_mdh_frames()`（如果 DH 显示开启）
  - `update_joint_axis_overlays()`（如果关节转轴显示开启）
  - `update_end_effector_pose_display()`

- `URDFViewer.update_end_effector_pose_display()`
  用当前链和关节角计算末端相对基座的位姿，并根据显示模式格式化文本

### 解析器相关

- `URDFParser.parse_urdf()`
  读取 XML，提取 link 和 joint 基础信息

- `URDFParser.build_multiple_trees()`
  生成树结构

- `URDFParser.identify_chains()`
  找出所有从根到叶子的链

- `URDFParser.get_chain_info()`
  生成链下拉框、DH 工具等需要的链数据

- `URDFParser.forward_kinematics()`
  计算所有 link / joint 位姿

- `URDFParser.get_robot_info()`
  把 FK 结果整理成主界面可直接使用的数据结构

## 4. 哪些地方最容易出错

### 4.1 欧拉角显示

位置：

- `main.py -> rotation_to_rpy()`
- `main.py -> get_orientation_display_values()`

风险：

- 欧拉角在接近奇异位姿时会存在多解
- UI 看到的 `RX/RY/RZ` 不一定是唯一解

建议：

- 内部继续使用旋转矩阵
- 用户查看姿态时优先支持 `Quaternion / Axis-Angle`

### 4.2 关节顺序与链顺序

位置：

- `urdf_parser.py -> get_chain_joint_data()`
- `main.py -> get_selected_chain_joint_values()`

风险：

- 如果链上的关节顺序和全局滑条顺序映射错了，末端位姿会错误

建议：

- 修改相关逻辑时，优先检查“关节名到关节值”的映射关系

### 4.3 URDF 相对路径

位置：

- `urdf_parser.py -> get_robot_info()`

风险：

- mesh 文件路径相对 URDF 所在目录解析
- 如果用户移动了 URDF 文件但没一起移动网格，可能导致模型空白

### 4.4 VTK 与 Qt 联动

位置：

- `main.py`
- `urdf_vtk_model.py`

风险：

- Qt 控件刷新和 VTK Actor 更新要同步
- 某些控件关闭后如果仍持有引用，可能导致对象状态不一致

## 5. 哪些地方后续最适合扩展

### 5.1 末端位姿显示

位置：

- `main.py -> update_end_effector_pose_display()`

可扩展方向：

- 增加齐次矩阵显示
- 增加复制到剪贴板
- 增加自定义基座 / 自定义末端选择

### 5.2 轨迹模块

位置：

- `main.py -> load_trajectory_file()`
- `main.py -> _parse_*trajectory_*()`

可扩展方向：

- 支持更多 CSV 列格式
- 支持 JSON / YAML 轨迹
- 支持速度、加速度显示

### 5.3 DH / MDH 工具

位置：

- `mdh_dialog.py`
- `urdf_parser.py`

可扩展方向：

- 增加更多导出模板
- 增加结果比对图
- 增加参数编辑后反向刷新模型

### 5.4 安装和打包

位置：

- `scripts/`
- `build_windows*.bat`

可扩展方向：

- 增加 Linux 一键桌面启动器
- 增加 macOS 启动包说明
- 增加自动检测系统依赖的脚本

