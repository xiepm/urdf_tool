#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
urdf_tool 主程序入口。

这个文件负责把 URDF 解析、VTK 可视化、关节控制、轨迹播放和位姿显示
整合到同一个桌面窗口中，是整个项目最核心的调度文件。
"""

import sys
import copy
import os
import math
import csv
import numpy as np
import tempfile
from math import pi
from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QFrame,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QListWidget,
    QListWidgetItem,
    QFileDialog,
    QLabel,
    QLineEdit,
    QGridLayout,
    QGroupBox,
    QMessageBox,
    QSlider,
    QTreeWidget,
    QTreeWidgetItem,
    QCheckBox,
    QDialog,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QComboBox,
    QScrollArea,
    QSplitter,
    QDesktopWidget,
)
from xml_editor import XMLEditor
from mdh_dialog import MDHDialog
from dh_conversion_dialog import DHConversionDialog
from decomp_dialog import DecompDialog
from PyQt5.QtCore import Qt, QUrl, QTimer
from PyQt5.QtGui import QDragEnterEvent, QDropEvent
from PyQt5 import sip
from vtk.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor
import vtk

from urdf_parser import URDFParser
from urdf_vtk_model import URDFModel
from simplify_mesh import create_detailed_approximation


class DragDropVTKWidget(QVTKRenderWindowInteractor):
    """支持把 `.urdf` 文件直接拖进三维视图的 VTK 控件。"""
    
    def __init__(self, parent=None):
        super().__init__()
        self.parent_viewer = parent
        self.setAcceptDrops(True)
    
    def dragEnterEvent(self, event: QDragEnterEvent):
        """Handle drag enter event"""
        if event.mimeData().hasUrls():
            # Check if any of the dragged files is a URDF file
            for url in event.mimeData().urls():
                if url.isLocalFile():
                    file_path = url.toLocalFile()
                    if file_path.lower().endswith('.urdf'):
                        event.acceptProposedAction()
                        return
        event.ignore()
    
    def dropEvent(self, event: QDropEvent):
        """Handle drop event"""
        if event.mimeData().hasUrls():
            for url in event.mimeData().urls():
                if url.isLocalFile():
                    file_path = url.toLocalFile()
                    if file_path.lower().endswith('.urdf'):
                        # Load the URDF file
                        if self.parent_viewer:
                            self.parent_viewer.load_urdf_file(file_path)
                        event.acceptProposedAction()
                        return
        event.ignore()


class URDFViewer(QMainWindow):
    """
    主窗口类，负责协调界面、解析器、三维视图和各种工具对话框。

    职责：
    - 构建和维护主界面
    - 响应用户操作并调用解析器刷新模型
    - 管理链选择、关节姿态、轨迹播放和叠加显示

    核心成员：
    - `current_urdf_file`：当前加载的 URDF 文件路径
    - `selected_chain`：当前选中的运动链
    - `joint_values`：当前关节角数组（内部统一使用弧度）
    - `models / models_collision`：当前 visual / collision VTK 模型

    使用方式：
    - 由 `main()` 创建
    - 用户主要通过按钮、滑条和下拉框与该窗口交互
    """

    def __init__(self):
        super().__init__()
        self.current_language = "en"
        self.models = []  # List to store loaded URDF models
        self.models_collision = []
        self.chains = []  # List to store kinematic chains
        self.mdh_frames_actors = []  # List to store DH/MDH frame actors
        self.mdh_text_actors = []  # List to store DH/MDH frame text actors
        self.joint_axis_actors = []  # List to store joint axis actors
        self.joint_axis_text_actors = []  # List to store joint axis labels
        self.current_dh_frame_convention = "mdh"
        self.selected_chain = None  # Currently selected chain
        self.selected_chain_index = 0  # Index of the currently selected chain
        self.current_urdf_file = None  # Path to the currently loaded URDF file
        self.collision_mesh_files = None
        
        self.joint_sliders = []  # List to store joint angle sliders
        self.joint_values = []  # List to store joint angle values
        self.revolute_joints = []  # List to store revolute joints
        self.joint_value_labels = []  # List to store joint value labels
        self.display_in_degrees = False  # False: rad, True: deg
        self.orientation_display_mode = "rpy"
        self.dh_tools_window = None
        self.dh_conversion_window = None
        self.trajectory_timer = QTimer(self)
        self.trajectory_timer.setSingleShot(True)
        self.trajectory_timer.timeout.connect(self.advance_trajectory_frame)
        self.trajectory_frames = []
        self.trajectory_times = None
        self.trajectory_index = 0
        self.trajectory_mode = None
        self.trajectory_playing = False
        self.init_ui()
        

    def init_ui(self):
        """初始化主界面，搭建左侧功能区、中间三维视图和右侧姿态控制区。"""
        self._ui_ready = False
        self.setWindowTitle("urdf_tool")
        self.apply_app_style()
        
        # Set window size
        window_width = 1420
        window_height = 900
        
        # Get screen size and calculate center position
        screen = QDesktopWidget().availableGeometry()
        x = (screen.width() - window_width) // 2
        y = (screen.height() - window_height) // 2
        
        # Set window geometry to be centered on screen
        self.setGeometry(x, y, 1540, window_height)

        # Create central widget and main layout
        central_widget = QWidget()
        central_widget.setObjectName("CentralWidget")
        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(18, 18, 18, 18)
        main_layout.setSpacing(18)

        # Create left panel for controls
        left_panel = QWidget()
        left_panel.setObjectName("SidePanel")
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(18, 18, 18, 18)
        left_layout.setSpacing(14)
        left_scroll_content = QWidget()
        left_scroll_layout = QVBoxLayout(left_scroll_content)
        left_scroll_layout.setContentsMargins(0, 0, 0, 0)
        left_scroll_layout.setSpacing(14)
        left_scroll_area = QScrollArea()
        left_scroll_area.setObjectName("InnerSideScroll")
        left_scroll_area.setWidgetResizable(True)
        left_scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll_area.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        left_scroll_area.setFrameShape(QFrame.NoFrame)
        left_scroll_area.setWidget(left_scroll_content)
        
        # Create right panel for joint controls
        right_panel = QWidget()
        right_panel.setObjectName("SidePanel")
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(18, 18, 18, 18)
        right_layout.setSpacing(14)
        right_scroll_content = QWidget()
        right_scroll_layout = QVBoxLayout(right_scroll_content)
        right_scroll_layout.setContentsMargins(0, 0, 0, 0)
        right_scroll_layout.setSpacing(14)
        right_scroll_area = QScrollArea()
        right_scroll_area.setObjectName("InnerSideScroll")
        right_scroll_area.setWidgetResizable(True)
        right_scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        right_scroll_area.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        right_scroll_area.setFrameShape(QFrame.NoFrame)
        right_scroll_area.setWidget(right_scroll_content)

        # Wrap both side panels in scroll areas so tall content stays usable
        left_scroll = QScrollArea()
        left_scroll.setObjectName("SideScroll")
        left_scroll.setWidgetResizable(True)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        left_scroll.setFrameShape(QFrame.NoFrame)
        left_scroll.setWidget(left_panel)

        right_scroll = QScrollArea()
        right_scroll.setObjectName("SideScroll")
        right_scroll.setWidgetResizable(True)
        right_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        right_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        right_scroll.setFrameShape(QFrame.NoFrame)
        right_scroll.setWidget(right_panel)

        # Create center panel for 3D view
        center_panel = QWidget()
        center_panel.setObjectName("CenterPanel")
        center_layout = QVBoxLayout(center_panel)
        center_layout.setContentsMargins(12, 12, 12, 12)
        center_layout.setSpacing(10)

        # Left panel header
        app_title = QLabel("urdf_tool")
        app_title.setObjectName("AppTitle")
        app_subtitle = QLabel("URDF 模型查看、编辑、坐标系分析与代码生成工具")
        app_subtitle.setObjectName("AppSubtitle")
        app_subtitle.setWordWrap(True)
        left_layout.addWidget(app_title)
        left_layout.addWidget(app_subtitle)
        language_row = QHBoxLayout()
        self.language_label = QLabel("Language")
        self.language_combo = QComboBox()
        self.language_combo.blockSignals(True)
        self.language_combo.addItem("English", "en")
        self.language_combo.addItem("中文", "zh")
        self.language_combo.blockSignals(False)
        self.language_combo.currentIndexChanged.connect(self.on_language_changed)
        language_row.addWidget(self.language_label)
        language_row.addWidget(self.language_combo)
        left_layout.addLayout(language_row)
        self.session_summary = QLabel("No robot loaded yet")
        self.session_summary.setObjectName("StatusCard")
        self.session_summary.setWordWrap(True)
        left_layout.addWidget(self.session_summary)
        
        # Create chain selection combo box
        self.structure_group = QGroupBox("Model")
        chain_selection_layout = QVBoxLayout()
        chain_selection_layout.setSpacing(8)
        self.chain_label = QLabel("Chain")
        chain_selection_layout.addWidget(self.chain_label)
        self.chain_combo = QComboBox()
        self.chain_combo.currentIndexChanged.connect(self.on_chain_selected)
        chain_selection_layout.addWidget(self.chain_combo)
        
        # Create link list widget
        self.links_label = QLabel("Links")
        chain_selection_layout.addWidget(self.links_label)
        self.link_list = QListWidget()
        self.link_list.setSelectionMode(QListWidget.SingleSelection)
        self.link_list.itemSelectionChanged.connect(self.on_link_selection_changed)
        chain_selection_layout.addWidget(self.link_list)
        
        self.structure_group.setLayout(chain_selection_layout)

        # Create button for opening URDF file
        self.btn_open = QPushButton("Load URDF")
        self.btn_open.setObjectName("PrimaryButton")
        self.btn_open.clicked.connect(self.open_urdf_file)
        
        # Create Edit button
        self.btn_edit = QPushButton("Edit Model")
        self.btn_edit.clicked.connect(self.edit_urdf_file)
        self.btn_edit.setToolTip("Open the current URDF file in an XML editor")

        # Create MDH button
        self.btn_mdh = QPushButton("DH Tools")
        self.btn_mdh.clicked.connect(self.show_mdh_parameters)

        self.btn_dh_convert = QPushButton("DH Convert")
        self.btn_dh_convert.clicked.connect(self.show_dh_conversion_dialog)
        
        self.btn_decomp = QPushButton("Collision Approx")
        self.btn_decomp.clicked.connect(self.decompose_collision_meshes)

        self.btn_set_joints = QPushButton("Pose Input")
        self.btn_set_joints.clicked.connect(self.open_set_joints_dialog)
        self.btn_load_trajectory = QPushButton("Load Trajectory")
        self.btn_load_trajectory.clicked.connect(self.load_trajectory_file)

        self.quick_group = QGroupBox("Quick Start")
        quick_layout = QVBoxLayout()
        quick_layout.setSpacing(10)
        quick_layout.addWidget(self.btn_open)
        quick_layout.addWidget(self.btn_set_joints)
        quick_layout.addWidget(self.btn_load_trajectory)
        self.quick_group.setLayout(quick_layout)

        self.analysis_group = QGroupBox("Analysis")
        analysis_layout = QVBoxLayout()
        analysis_layout.setSpacing(10)
        analysis_layout.addWidget(self.btn_mdh)
        analysis_layout.addWidget(self.btn_dh_convert)
        self.analysis_group.setLayout(analysis_layout)

        self.advanced_group = QGroupBox("Advanced")
        advanced_layout = QVBoxLayout()
        advanced_layout.setSpacing(10)
        advanced_layout.addWidget(self.btn_edit)
        advanced_layout.addWidget(self.btn_decomp)
        self.advanced_group.setLayout(advanced_layout)

        # Create transparency controls
        self.view_group = QGroupBox("View")
        transparency_layout = QVBoxLayout()
        transparency_layout.setSpacing(10)

        # Transparency slider
        self.opacity_label = QLabel("Robot Opacity")
        transparency_layout.addWidget(self.opacity_label)
        self.transparency_slider = QSlider(Qt.Horizontal)
        self.transparency_slider.setMinimum(0)
        self.transparency_slider.setMaximum(100)
        self.transparency_slider.setValue(100)  # Default to fully opaque
        self.transparency_slider.setTickPosition(QSlider.TicksBelow)
        self.transparency_slider.setTickInterval(10)
        self.transparency_slider.valueChanged.connect(self.apply_transparency)
        transparency_layout.addWidget(self.transparency_slider)

        self.view_group.setLayout(transparency_layout)

        # Create checkboxes for frame visibility
        self.visibility_group = QGroupBox("Overlays")
        visibility_layout = QVBoxLayout()
        visibility_layout.setSpacing(8)
        
        self.cb_link_frames = QCheckBox("Link Frames")
        self.cb_link_frames.setChecked(True)
        self.cb_link_frames.stateChanged.connect(self.toggle_link_frames)
        
        self.cb_mdh_frames = QCheckBox("DH Frames")
        self.cb_mdh_frames.setChecked(False)
        self.cb_mdh_frames.stateChanged.connect(self.toggle_mdh_frames)

        self.dh_frame_combo = QComboBox()
        self.dh_frame_combo.addItem("MDH Frames", "mdh")
        self.dh_frame_combo.addItem("Standard DH Frames", "standard")
        self.dh_frame_combo.currentIndexChanged.connect(self.on_dh_frame_convention_changed)
        self.dh_frame_combo.setEnabled(False)

        self.cb_xray_frames = QCheckBox("X-Ray With Frames")
        self.cb_xray_frames.setChecked(True)
        self.cb_xray_frames.stateChanged.connect(self.on_frame_visibility_options_changed)
        
        self.cb_collision = QCheckBox("Collision Meshes")
        self.cb_collision.setChecked(True)
        self.cb_collision.stateChanged.connect(self.toggle_collision)

        self.cb_joint_axes = QCheckBox("Joint Axes")
        self.cb_joint_axes.setChecked(False)
        self.cb_joint_axes.stateChanged.connect(self.toggle_joint_axes)
        
        visibility_layout.addWidget(self.cb_link_frames)
        visibility_layout.addWidget(self.cb_mdh_frames)
        visibility_layout.addWidget(self.dh_frame_combo)
        visibility_layout.addWidget(self.cb_xray_frames)
        visibility_layout.addWidget(self.cb_joint_axes)
        visibility_layout.addWidget(self.cb_collision)

        self.visibility_group.setLayout(visibility_layout)

        # Add widgets to left panel
        left_scroll_layout.addWidget(self.structure_group)
        left_scroll_layout.addWidget(self.quick_group)
        left_scroll_layout.addWidget(self.analysis_group)
        left_scroll_layout.addWidget(self.advanced_group)
        left_scroll_layout.addWidget(self.view_group)
        left_scroll_layout.addWidget(self.visibility_group)
        left_scroll_layout.addStretch()
        left_layout.addWidget(left_scroll_area, 1)

        # Add current file label at the bottom of left panel
        self.current_file_label = QLabel("Current File: None")
        self.current_file_label.setWordWrap(True)
        self.current_file_label.setAlignment(Qt.AlignLeft | Qt.AlignBottom)
        self.current_file_label.setObjectName("FooterNote")
        left_layout.addWidget(self.current_file_label)

        # Set fixed width for left panel
        left_scroll.setFixedWidth(376)

        # Create VTK widget for 3D visualization with drag-and-drop support
        self.vtk_widget = DragDropVTKWidget(self)
        self.vtk_widget.setObjectName("Viewport")

        viewport_header = QFrame()
        viewport_header.setObjectName("ViewportHeader")
        viewport_header_layout = QHBoxLayout(viewport_header)
        viewport_header_layout.setContentsMargins(14, 10, 14, 10)
        viewport_header_layout.setSpacing(12)
        viewport_title_box = QVBoxLayout()
        viewport_title_box.setSpacing(2)
        self.viewport_title = QLabel("Viewport")
        self.viewport_title.setObjectName("SectionTitle")
        self.viewport_subtitle = QLabel("Drag a `.urdf` file here or use Load URDF to open a robot")
        self.viewport_subtitle.setObjectName("SectionSubtitle")
        self.viewport_subtitle.setWordWrap(True)
        viewport_title_box.addWidget(self.viewport_title)
        viewport_title_box.addWidget(self.viewport_subtitle)
        viewport_header_layout.addLayout(viewport_title_box)
        viewport_header_layout.addStretch()
        viewport_right_box = QVBoxLayout()
        viewport_right_box.setContentsMargins(0, 0, 0, 0)
        viewport_right_box.setSpacing(8)
        viewport_right_box.setAlignment(Qt.AlignTop | Qt.AlignRight)
        viewport_toggle_row = QHBoxLayout()
        viewport_toggle_row.setContentsMargins(0, 0, 0, 0)
        viewport_toggle_row.setSpacing(8)
        viewport_toggle_row.setAlignment(Qt.AlignRight)
        self.btn_view_link_frames = QPushButton("Links")
        self.btn_view_link_frames.setObjectName("ViewportToggle")
        self.btn_view_link_frames.setCheckable(True)
        self.btn_view_link_frames.setChecked(True)
        self.btn_view_link_frames.clicked.connect(
            lambda checked: self.cb_link_frames.setChecked(checked)
        )
        self.btn_view_dh_frames = QPushButton("DH")
        self.btn_view_dh_frames.setObjectName("ViewportToggle")
        self.btn_view_dh_frames.setCheckable(True)
        self.btn_view_dh_frames.setChecked(False)
        self.btn_view_dh_frames.clicked.connect(
            lambda checked: self.cb_mdh_frames.setChecked(checked)
        )
        self.btn_view_collision = QPushButton("Collision")
        self.btn_view_collision.setObjectName("ViewportToggle")
        self.btn_view_collision.setCheckable(True)
        self.btn_view_collision.setChecked(True)
        self.btn_view_collision.clicked.connect(
            lambda checked: self.cb_collision.setChecked(checked)
        )
        self.btn_view_joint_axes = QPushButton("Axes")
        self.btn_view_joint_axes.setObjectName("ViewportToggle")
        self.btn_view_joint_axes.setCheckable(True)
        self.btn_view_joint_axes.setChecked(False)
        self.btn_view_joint_axes.clicked.connect(
            lambda checked: self.cb_joint_axes.setChecked(checked)
        )
        viewport_toggle_row.addWidget(self.btn_view_link_frames)
        viewport_toggle_row.addWidget(self.btn_view_dh_frames)
        viewport_toggle_row.addWidget(self.btn_view_joint_axes)
        viewport_toggle_row.addWidget(self.btn_view_collision)
        center_layout.addWidget(viewport_header)

        # Create a scroll area for joint controls
        joint_scroll_area = QScrollArea()
        joint_scroll_area.setWidgetResizable(True)
        joint_scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        joint_scroll_area.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        
        # Create a widget to hold all joint controls
        self.joint_container = QWidget()
        self.joint_layout = QVBoxLayout(self.joint_container)
        self.joint_layout.setContentsMargins(6, 6, 6, 6)
        self.joint_layout.setSpacing(12)
        
        # Add a label explaining the sliders
        self.joint_label = QLabel("Adjust joint angles")
        self.joint_label.setObjectName("SectionSubtitle")
        self.joint_layout.addWidget(self.joint_label)
        
        # We'll add sliders dynamically when a URDF is loaded
        
        # Set the container as the scroll area's widget
        joint_scroll_area.setWidget(self.joint_container)
        
        # Create a group box to contain the scroll area
        self.joint_group = QGroupBox("Pose")
        joint_group_layout = QVBoxLayout(self.joint_group)
        joint_group_layout.setContentsMargins(12, 10, 12, 12)
        joint_group_layout.setSpacing(12)
        joint_scroll_area.setMinimumHeight(520)
        
        # Add reset and random buttons
        buttons_layout = QHBoxLayout()
        buttons_layout.setSpacing(8)
        btn_reset = QPushButton("Reset")
        btn_reset.clicked.connect(self.reset_joints)
        btn_random = QPushButton("Random")
        btn_random.clicked.connect(self.randomize_joints)
        buttons_layout.addWidget(btn_reset)
        buttons_layout.addWidget(btn_random)
        # Units toggle next to Reset/Random
        self.units_combo = QComboBox()
        self.units_combo.addItems(["rad", "deg"])
        self.units_combo.setCurrentText("rad")
        self.units_combo.currentTextChanged.connect(self.on_units_changed)
        buttons_layout.addWidget(self.units_combo)
        joint_group_layout.addLayout(buttons_layout)
        
        joint_group_layout.addWidget(joint_scroll_area)
        
        # Add joint group to right panel
        self.joints_title = QLabel("Joint Pose")
        self.joints_title.setObjectName("AppTitle")
        self.joints_subtitle = QLabel("Use sliders, units, and quick actions to pose the robot")
        self.joints_subtitle.setObjectName("AppSubtitle")
        self.joints_subtitle.setWordWrap(True)
        right_layout.addWidget(self.joints_title)
        right_layout.addWidget(self.joints_subtitle)

        self.trajectory_group = QGroupBox("Trajectory")
        trajectory_group_layout = QVBoxLayout(self.trajectory_group)
        trajectory_group_layout.setContentsMargins(12, 10, 12, 12)
        trajectory_group_layout.setSpacing(8)
        self.trajectory_group.setMaximumHeight(155)
        self.trajectory_status = QLabel("No trajectory loaded")
        self.trajectory_status.setWordWrap(True)
        trajectory_group_layout.addWidget(self.trajectory_status)
        trajectory_buttons_layout = QHBoxLayout()
        self.btn_play_trajectory = QPushButton("Play")
        self.btn_play_trajectory.clicked.connect(self.toggle_trajectory_playback)
        self.btn_stop_trajectory = QPushButton("Stop")
        self.btn_stop_trajectory.clicked.connect(self.stop_trajectory_playback)
        trajectory_buttons_layout.addWidget(self.btn_play_trajectory)
        trajectory_buttons_layout.addWidget(self.btn_stop_trajectory)
        trajectory_group_layout.addLayout(trajectory_buttons_layout)
        self.trajectory_slider = QSlider(Qt.Horizontal)
        self.trajectory_slider.setMinimum(0)
        self.trajectory_slider.setMaximum(0)
        self.trajectory_slider.setValue(0)
        self.trajectory_slider.setEnabled(False)
        self.trajectory_slider.valueChanged.connect(self.on_trajectory_slider_changed)
        trajectory_group_layout.addWidget(self.trajectory_slider)
        self.trajectory_frame_label = QLabel("Frame: 0 / 0")
        trajectory_group_layout.addWidget(self.trajectory_frame_label)

        self.tcp_pose_group = QGroupBox("TCP Pose")
        tcp_pose_layout = QVBoxLayout(self.tcp_pose_group)
        tcp_pose_layout.setContentsMargins(12, 10, 12, 12)
        tcp_pose_layout.setSpacing(10)
        self.tcp_pose_hint = QLabel("Real-time pose of the selected chain end-effector relative to the base")
        self.tcp_pose_hint.setObjectName("SectionSubtitle")
        self.tcp_pose_hint.setWordWrap(True)
        self.tcp_pose_hint.hide()
        tcp_mode_row = QHBoxLayout()
        tcp_mode_row.setContentsMargins(0, 0, 0, 0)
        tcp_mode_row.setSpacing(8)
        self.tcp_orientation_mode_label = QLabel("Orientation")
        self.tcp_orientation_mode_combo = QComboBox()
        self.tcp_orientation_mode_combo.addItem("RPY", "rpy")
        self.tcp_orientation_mode_combo.addItem("Quaternion", "quaternion")
        self.tcp_orientation_mode_combo.addItem("Axis-Angle", "axis_angle")
        self.tcp_orientation_mode_combo.setCurrentIndex(0)
        self.tcp_orientation_mode_combo.currentIndexChanged.connect(self.on_orientation_mode_changed)
        tcp_mode_row.addWidget(self.tcp_orientation_mode_label)
        tcp_mode_row.addWidget(self.tcp_orientation_mode_combo, 1)
        tcp_pose_layout.addLayout(tcp_mode_row)
        tcp_grid = QGridLayout()
        tcp_grid.setHorizontalSpacing(10)
        tcp_grid.setVerticalSpacing(8)
        self.pose_value_edits = {}
        self.pose_unit_labels = {}
        self.pose_field_labels = {}
        self.pose_field_containers = {}
        self.pose_field_placeholders = {}
        pose_fields = (
            ("X", "mm", 0, 0),
            ("O1", "deg", 0, 3),
            ("Y", "mm", 1, 0),
            ("O2", "deg", 1, 3),
            ("Z", "mm", 2, 0),
            ("O3", "deg", 2, 3),
            ("O4", "", 3, 3),
        )
        for field_name, unit_text, row, column in pose_fields:
            field_label = QLabel(field_name)
            field_label.setObjectName("PoseFieldLabel")
            field_label.setAlignment(Qt.AlignCenter)
            value_edit = QLineEdit("0.000")
            value_edit.setReadOnly(True)
            value_edit.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value_edit.setMinimumWidth(92)
            value_edit.setObjectName("PoseValue")
            unit_label = QLabel(unit_text)
            unit_label.setObjectName("PoseUnitLabel")
            container = QWidget()
            container_layout = QHBoxLayout(container)
            container_layout.setContentsMargins(0, 0, 0, 0)
            container_layout.setSpacing(10)
            container_layout.addWidget(field_label)
            container_layout.addWidget(value_edit)
            container_layout.addWidget(unit_label)
            container.setObjectName("PoseFieldContainer")
            if column == 0 and row == 3:
                placeholder = QWidget()
                placeholder.setFixedHeight(1)
                tcp_grid.addWidget(placeholder, row, column, 1, 3)
                self.pose_field_placeholders[field_name] = placeholder
                container.hide()
                self.pose_field_containers[field_name] = container
                self.pose_field_labels[field_name] = field_label
                self.pose_value_edits[field_name] = value_edit
                self.pose_unit_labels[field_name] = unit_label
                continue
            tcp_grid.addWidget(container, row, column, 1, 3)
            self.pose_field_containers[field_name] = container
            self.pose_field_labels[field_name] = field_label
            self.pose_value_edits[field_name] = value_edit
            self.pose_unit_labels[field_name] = unit_label
        tcp_pose_layout.addLayout(tcp_grid)
        self.tcp_pose_group.setMaximumWidth(360)
        self.tcp_pose_group.setMinimumWidth(360)
        viewport_right_box.addLayout(viewport_toggle_row)
        viewport_right_box.addWidget(self.tcp_pose_group, 0, Qt.AlignRight)
        viewport_header_layout.addLayout(viewport_right_box)
        center_layout.addWidget(self.vtk_widget, 1)
        self.update_pose_unit_labels()

        right_scroll_layout.addWidget(self.trajectory_group)
        right_scroll_layout.addWidget(self.joint_group, 1)
        right_scroll_layout.addStretch()
        right_layout.addWidget(right_scroll_area, 1)
        
        # Set fixed width for right panel
        right_scroll.setFixedWidth(470)

        # Add panels to main layout
        main_layout.addWidget(left_scroll)
        main_layout.addWidget(center_panel, 1)
        main_layout.addWidget(right_scroll)

        # Set central widget
        self.setCentralWidget(central_widget)

        # Set up VTK rendering
        self.renderer = vtk.vtkRenderer()
        self.renderer.SetGradientBackground(True)
        self.renderer.SetBackground(0.96, 0.97, 0.99)
        self.renderer.SetBackground2(0.86, 0.90, 0.95)
        self.vtk_widget.GetRenderWindow().AddRenderer(self.renderer)

        # Set up interactor
        self.interactor = self.vtk_widget.GetRenderWindow().GetInteractor()

        # Configure interactor style for rotation with left mouse button
        style = vtk.vtkInteractorStyleTrackballCamera()
        self.interactor.SetInteractorStyle(style)

        # Initialize interactor
        self.interactor.Initialize()

        # Add world axes for reference
        # self.add_world_axes()

        # Start the interactor
        self.interactor.Start()
        self._ui_ready = True
        self.retranslate_ui()

    def tr_text(self, en, zh):
        return zh if self.current_language == "zh" else en

    def _qt_alive(self, name):
        widget = getattr(self, name, None)
        if widget is None:
            return None
        try:
            if sip.isdeleted(widget):
                return None
        except Exception:
            return None
        return widget

    def on_language_changed(self, *_args):
        if not getattr(self, "_ui_ready", False):
            return
        language_combo = self._qt_alive("language_combo")
        if language_combo is None:
            return
        self.current_language = language_combo.currentData()
        self.retranslate_ui()
        if self.dh_tools_window is not None:
            try:
                if sip.isdeleted(self.dh_tools_window):
                    self.dh_tools_window = None
                else:
                    self.dh_tools_window.current_language = self.current_language
                    self.dh_tools_window.retranslate_ui()
            except Exception:
                pass
        if self.dh_conversion_window is not None:
            try:
                if sip.isdeleted(self.dh_conversion_window):
                    self.dh_conversion_window = None
                else:
                    self.dh_conversion_window.current_language = self.current_language
            except Exception:
                pass

    def retranslate_ui(self):
        language_label = self._qt_alive("language_label")
        if language_label is not None:
            language_label.setText(self.tr_text("Language", "语言"))
        session_summary = self._qt_alive("session_summary")
        if session_summary is not None:
            session_summary.setText(
                self.tr_text("No robot loaded yet", "尚未加载机器人")
                if not self.current_urdf_file else self.session_summary.text()
            )
        structure_group = self._qt_alive("structure_group")
        if structure_group is not None:
            structure_group.setTitle(self.tr_text("Model", "模型"))
        chain_label = self._qt_alive("chain_label")
        if chain_label is not None:
            chain_label.setText(self.tr_text("Chain", "链"))
        links_label = self._qt_alive("links_label")
        if links_label is not None:
            links_label.setText(self.tr_text("Links", "连杆"))
        quick_group = self._qt_alive("quick_group")
        if quick_group is not None:
            quick_group.setTitle(self.tr_text("Quick Start", "快速开始"))
        analysis_group = self._qt_alive("analysis_group")
        if analysis_group is not None:
            analysis_group.setTitle(self.tr_text("Analysis", "分析工具"))
        advanced_group = self._qt_alive("advanced_group")
        if advanced_group is not None:
            advanced_group.setTitle(self.tr_text("Advanced", "高级功能"))
        view_group = self._qt_alive("view_group")
        if view_group is not None:
            view_group.setTitle(self.tr_text("View", "视图"))
        visibility_group = self._qt_alive("visibility_group")
        if visibility_group is not None:
            visibility_group.setTitle(self.tr_text("Overlays", "叠加显示"))
        btn_open = self._qt_alive("btn_open")
        if btn_open is not None:
            btn_open.setText(self.tr_text("Load URDF", "加载 URDF"))
        btn_edit = self._qt_alive("btn_edit")
        if btn_edit is not None:
            btn_edit.setText(self.tr_text("Edit Model", "编辑模型"))
        btn_set_joints = self._qt_alive("btn_set_joints")
        if btn_set_joints is not None:
            btn_set_joints.setText(self.tr_text("Pose Input", "输入姿态"))
        btn_load_trajectory = self._qt_alive("btn_load_trajectory")
        if btn_load_trajectory is not None:
            btn_load_trajectory.setText(self.tr_text("Load Trajectory", "加载轨迹"))
        btn_mdh = self._qt_alive("btn_mdh")
        if btn_mdh is not None:
            btn_mdh.setText(self.tr_text("DH Tools", "DH 工具"))
        btn_dh_convert = self._qt_alive("btn_dh_convert")
        if btn_dh_convert is not None:
            btn_dh_convert.setText(self.tr_text("DH Convert", "DH 转换"))
        btn_decomp = self._qt_alive("btn_decomp")
        if btn_decomp is not None:
            btn_decomp.setText(self.tr_text("Collision Approx", "碰撞近似"))
        opacity_label = self._qt_alive("opacity_label")
        if opacity_label is not None:
            opacity_label.setText(self.tr_text("Robot Opacity", "机器人透明度"))
        cb_link_frames = self._qt_alive("cb_link_frames")
        if cb_link_frames is not None:
            cb_link_frames.setText(self.tr_text("Link Frames", "连杆坐标系"))
        cb_mdh_frames = self._qt_alive("cb_mdh_frames")
        if cb_mdh_frames is not None:
            cb_mdh_frames.setText(self.tr_text("DH Frames", "DH 坐标系"))
        cb_xray_frames = self._qt_alive("cb_xray_frames")
        if cb_xray_frames is not None:
            cb_xray_frames.setText(self.tr_text("X-Ray With Frames", "显示坐标系时透视"))
        cb_joint_axes = self._qt_alive("cb_joint_axes")
        if cb_joint_axes is not None:
            cb_joint_axes.setText(self.tr_text("Joint Axes", "关节转轴"))
        cb_collision = self._qt_alive("cb_collision")
        if cb_collision is not None:
            cb_collision.setText(self.tr_text("Collision Meshes", "碰撞网格"))
        viewport_title = self._qt_alive("viewport_title")
        if viewport_title is not None:
            viewport_title.setText(self.tr_text("Viewport", "视图窗口"))
        viewport_subtitle = self._qt_alive("viewport_subtitle")
        if viewport_subtitle is not None:
            viewport_subtitle.setText(self.tr_text(
                "Drag a `.urdf` file here or use Load URDF to open a robot",
                "把 `.urdf` 文件拖到这里，或点击“加载 URDF”打开机器人",
            ))
        joint_label = self._qt_alive("joint_label")
        if joint_label is not None:
            joint_label.setText(self.tr_text("Adjust joint angles", "调整关节角"))
        joint_group = self._qt_alive("joint_group")
        if joint_group is not None:
            joint_group.setTitle(self.tr_text("Pose", "姿态"))
        joints_title = self._qt_alive("joints_title")
        if joints_title is not None:
            joints_title.setText(self.tr_text("Joint Pose", "关节姿态"))
        joints_subtitle = self._qt_alive("joints_subtitle")
        if joints_subtitle is not None:
            joints_subtitle.setText(self.tr_text(
                "Use sliders, units, and quick actions to pose the robot",
                "使用滑条、单位和快捷操作来调整机器人姿态",
            ))
        trajectory_group = self._qt_alive("trajectory_group")
        if trajectory_group is not None:
            trajectory_group.setTitle(self.tr_text("Trajectory", "轨迹播放"))
        tcp_pose_group = self._qt_alive("tcp_pose_group")
        if tcp_pose_group is not None:
            tcp_pose_group.setTitle(self.tr_text("TCP Pose", "末端位姿"))
        tcp_orientation_mode_label = self._qt_alive("tcp_orientation_mode_label")
        if tcp_orientation_mode_label is not None:
            tcp_orientation_mode_label.setText(self.tr_text("Orientation", "姿态"))
        tcp_orientation_mode_combo = self._qt_alive("tcp_orientation_mode_combo")
        if tcp_orientation_mode_combo is not None:
            tcp_orientation_mode_combo.setItemText(0, "RPY")
            tcp_orientation_mode_combo.setItemText(1, self.tr_text("Quaternion", "四元数"))
            tcp_orientation_mode_combo.setItemText(2, self.tr_text("Axis-Angle", "轴角"))
        tcp_pose_hint = self._qt_alive("tcp_pose_hint")
        if tcp_pose_hint is not None:
            tcp_pose_hint.setText(self.tr_text(
                "Real-time pose of the selected chain end-effector relative to the base",
                "实时显示当前选中链末端相对基座的位姿",
            ))
        trajectory_status = self._qt_alive("trajectory_status")
        if trajectory_status is not None and not self.trajectory_frames:
            trajectory_status.setText(self.tr_text("No trajectory loaded", "尚未加载轨迹"))
        btn_play_trajectory = self._qt_alive("btn_play_trajectory")
        if btn_play_trajectory is not None:
            btn_play_trajectory.setText(
                self.tr_text("Pause", "暂停") if self.trajectory_playing else self.tr_text("Play", "播放")
            )
        btn_stop_trajectory = self._qt_alive("btn_stop_trajectory")
        if btn_stop_trajectory is not None:
            btn_stop_trajectory.setText(self.tr_text("Stop", "停止"))
        trajectory_frame_label = self._qt_alive("trajectory_frame_label")
        if trajectory_frame_label is not None and not self.trajectory_frames:
            trajectory_frame_label.setText(self.tr_text("Frame: 0 / 0", "帧：0 / 0"))
        btn_view_link_frames = self._qt_alive("btn_view_link_frames")
        if btn_view_link_frames is not None:
            btn_view_link_frames.setText(self.tr_text("Links", "连杆"))
        btn_view_dh_frames = self._qt_alive("btn_view_dh_frames")
        if btn_view_dh_frames is not None:
            btn_view_dh_frames.setText("DH")
        btn_view_joint_axes = self._qt_alive("btn_view_joint_axes")
        if btn_view_joint_axes is not None:
            btn_view_joint_axes.setText(self.tr_text("Axes", "转轴"))
        btn_view_collision = self._qt_alive("btn_view_collision")
        if btn_view_collision is not None:
            btn_view_collision.setText(self.tr_text("Collision", "碰撞"))
        dh_frame_combo = self._qt_alive("dh_frame_combo")
        if dh_frame_combo is not None:
            dh_frame_combo.setItemText(0, self.tr_text("MDH Frames", "MDH 坐标系"))
            dh_frame_combo.setItemText(1, self.tr_text("Standard DH Frames", "标准 DH 坐标系"))
        self.update_current_file_label()

    def apply_app_style(self):
        """Apply a cleaner visual style to the main window."""
        self.setStyleSheet(
            """
            QMainWindow, QWidget#CentralWidget {
                background: #eef3f8;
                color: #1f2a37;
                font-size: 13px;
            }
            QWidget#SidePanel, QWidget#CenterPanel {
                background: #f8fbff;
                border: 1px solid #d9e3ef;
                border-radius: 18px;
            }
            QScrollArea#SideScroll, QScrollArea#InnerSideScroll {
                background: transparent;
                border: none;
            }
            QScrollArea#SideScroll > QWidget > QWidget#SidePanel {
                background: #f8fbff;
            }
            QFrame#ViewportHeader {
                background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                    stop:0 #ffffff, stop:1 #edf5ff);
                border: 1px solid #d9e3ef;
                border-radius: 14px;
            }
            QLabel#StatusCard {
                background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                    stop:0 #e8f3ff, stop:1 #f8fbff);
                border: 1px solid #cadef4;
                border-radius: 14px;
                padding: 10px 12px;
                color: #35516e;
            }
            QGroupBox {
                font-weight: 700;
                border: 1px solid #d9e3ef;
                border-radius: 14px;
                margin-top: 14px;
                padding-top: 14px;
                background: #ffffff;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 14px;
                padding: 0 6px 0 6px;
                color: #24415f;
            }
            QLabel#AppTitle {
                font-size: 22px;
                font-weight: 700;
                color: #16324f;
            }
            QLabel#AppSubtitle, QLabel#SectionSubtitle {
                color: #60758d;
            }
            QLabel#FooterNote {
                color: #60758d;
                padding-top: 6px;
            }
            QLabel#SectionTitle {
                font-size: 16px;
                font-weight: 700;
                color: #16324f;
            }
            QWidget#JointCard {
                background: #ffffff;
                border: 1px solid #d9e3ef;
                border-radius: 12px;
            }
            QLabel#JointCardTitle {
                font-weight: 700;
                color: #24415f;
                padding-bottom: 2px;
            }
            QLabel#PoseFieldLabel {
                background: #eef4fb;
                border: 1px solid #cfdbe8;
                border-radius: 8px;
                color: #24415f;
                font-weight: 700;
                min-width: 32px;
                min-height: 30px;
                padding: 4px 6px;
            }
            QLineEdit#PoseValue {
                background: #fdfefe;
                border: 1px solid #cfdbe8;
                border-radius: 8px;
                padding: 5px 8px;
                min-height: 30px;
                color: #1f2a37;
            }
            QLabel#PoseUnitLabel {
                color: #60758d;
                min-width: 26px;
            }
            QPushButton {
                background: #ffffff;
                border: 1px solid #c6d5e5;
                border-radius: 10px;
                padding: 10px 14px;
                font-weight: 600;
                text-align: left;
                min-height: 42px;
            }
            QPushButton:hover {
                background: #f0f6ff;
                border-color: #8eb6df;
            }
            QPushButton:pressed {
                background: #dfeeff;
            }
            QPushButton#PrimaryButton {
                background: #1d6fdc;
                color: white;
                border-color: #1d6fdc;
            }
            QPushButton#ViewportToggle {
                min-height: 34px;
                padding: 8px 12px;
                border-radius: 9px;
            }
            QPushButton#ViewportToggle:checked {
                background: #dcecff;
                border-color: #8eb6df;
                color: #16324f;
            }
            QPushButton#PrimaryButton:hover {
                background: #145fbe;
                border-color: #145fbe;
            }
            QComboBox, QLineEdit, QListWidget, QScrollArea, QTableWidget {
                background: #ffffff;
                border: 1px solid #cfdbe8;
                border-radius: 10px;
                padding: 6px 8px;
                min-height: 28px;
            }
            QComboBox QAbstractItemView {
                background: #ffffff;
                color: #1f2a37;
                border: 1px solid #cfdbe8;
                selection-background-color: #dcecff;
                selection-color: #16324f;
                outline: 0;
            }
            QComboBox QAbstractItemView::item {
                min-height: 28px;
                padding: 4px 8px;
                color: #1f2a37;
            }
            QComboBox QAbstractItemView::item:selected {
                background: #dcecff;
                color: #16324f;
            }
            QScrollBar:vertical {
                background: #edf3fa;
                width: 10px;
                margin: 2px;
                border-radius: 5px;
            }
            QScrollBar::handle:vertical {
                background: #b7c9dd;
                min-height: 28px;
                border-radius: 5px;
            }
            QScrollBar::handle:vertical:hover {
                background: #92afcc;
            }
            QScrollBar::add-line:vertical,
            QScrollBar::sub-line:vertical,
            QScrollBar::add-page:vertical,
            QScrollBar::sub-page:vertical {
                background: none;
                height: 0px;
            }
            QListWidget {
                padding: 8px;
            }
            QListWidget::item {
                padding: 5px 6px;
                border-radius: 6px;
            }
            QListWidget::item:selected {
                background: #dcecff;
                color: #16324f;
            }
            QSlider::groove:horizontal {
                height: 6px;
                background: #d7e2ef;
                border-radius: 3px;
            }
            QSlider::handle:horizontal {
                background: #1d6fdc;
                border: 2px solid #ffffff;
                width: 16px;
                margin: -6px 0;
                border-radius: 10px;
            }
            QCheckBox {
                spacing: 8px;
            }
            QCheckBox::indicator {
                width: 18px;
                height: 18px;
                border-radius: 5px;
                border: 1px solid #9bb4cf;
                background: #ffffff;
            }
            QCheckBox::indicator:checked {
                background: #1d6fdc;
                border-color: #1d6fdc;
            }
            """
        )

    def add_world_axes(self):
        """Add world coordinate axes to the scene"""
        axes = vtk.vtkAxesActor()
        axes.SetTotalLength(0.1, 0.1, 0.1)  # Set the length of the axes
        axes.SetShaftType(0)
        axes.SetAxisLabels(0)  # Not Show labels
        axes.SetCylinderRadius(0.02)

        # Add the axes to the renderer
        self.renderer.AddActor(axes)

    def load_urdf_file(self, filename):
        """
        功能：
            加载一个 URDF 文件，并创建整套主界面可视化对象。

        参数：
            filename (str): 用户选择的 URDF 文件路径。

        返回值：
            无。

        处理流程：
            1. 清理旧模型和旧状态
            2. 调用 `URDFParser` 解析 URDF
            3. 提取 visual / collision / chain / joint 数据
            4. 创建三维模型和关节滑条
            5. 初始化链选择和末端位姿显示

        注意事项：
            - 该函数是主程序最核心的加载入口
            - 如果 URDF 或 mesh 路径异常，会弹出错误框而不是静默失败
        """
        if filename and os.path.exists(filename):
            # Clear previous models
            self.clear_models()

            # Parse the URDF file
            try:
                parser = URDFParser(filename)
                
                # Get robot info for visualization
                (link_names,
                link_mesh_files,
                link_mesh_transformations,
                link_frames,
                link_colors,
                joint_names,
                joint_frames,
                joint_types,
                joint_axes,
                joint_parent_links,
                joint_child_links,
                collision_mesh_files,
                collision_mesh_transformations,
                ) = parser.get_robot_info()
                
                # Store revolute joints for slider controls
                self.revolute_joints = []
                for i, joint_type in enumerate(joint_types):
                    if joint_type == 'revolute':
                        self.revolute_joints.append({
                            'name': joint_names[i],
                            'index': i,
                            'parent': joint_parent_links[i],
                            'child': joint_child_links[i],
                            'axis': joint_axes[i]
                        })
                
                # Create joint sliders
                self.create_joint_sliders()
                
                # Get chain information
                self.chains, trees = parser.get_chain_info()
                
                # Create models for each link
                for i in range(len(link_names)):
                    self.add_urdf_model(
                        link_names[i],
                        link_mesh_files[i],
                        link_mesh_transformations[i],
                        link_frames[i],
                        link_colors[i],
                    )
                
                # Create models for each collision link
                for i in range(len(collision_mesh_files)):
                    self.add_urdf_model(
                        f"collision_{i}",
                        collision_mesh_files[i],
                        collision_mesh_transformations[i],
                        None,
                        None,
                        model_type='collision'
                    )
                    
                
                # use link mesh files to be decomposed
                self.collision_mesh_files = [f for f in collision_mesh_files if f is not None]

                
                # Populate the chain tree
                self.populate_chain_tree()

                if hasattr(self, "cb_joint_axes") and self.cb_joint_axes.isChecked():
                    self.update_joint_axis_overlays(
                        joint_names=joint_names,
                        joint_frames=joint_frames,
                        joint_axes=joint_axes,
                        joint_types=joint_types,
                    )

                # Reset camera to show all actors
                self.renderer.ResetCamera()
                self.vtk_widget.GetRenderWindow().Render()
                
                # Store the current URDF file path only after successful loading
                self.current_urdf_file = filename
                self.update_end_effector_pose_display()
                
                # Update the current file label
                self.update_current_file_label()

            except Exception as e:
                QMessageBox.critical(
                    self, "Error", f"Failed to load URDF file: {str(e)}"
                )
    
    def open_urdf_file(self):
        """Open a URDF file dialog and load the selected file"""
        filename, _ = QFileDialog.getOpenFileName(
            self, "Open URDF File", "", "URDF Files (*.urdf)"
        )
        
        if filename:
            self.load_urdf_file(filename)

    def add_urdf_model(self, name, mesh_file, mesh_transform, frame, color, model_type='visual'):

        """Add a URDF model to the scene"""
        try:
            # Create a new URDF model with axis text (using link name as the text)
            model = URDFModel(name, mesh_file, mesh_transform, frame, color, axis_text=name)

             # Add the model to our list
            if model_type == 'visual':
                self.models.append(model)
            elif model_type == 'collision':
                self.models_collision.append(model)

            # Add the actor to the renderer
            self.renderer.AddActor(model.actor)

            # Add the axes actor to the renderer
            if model.axes_actor is not None:
                self.renderer.AddActor(model.axes_actor)
            
            # Add the text actor to the renderer if it exists
            if model.text_actor is not None:
                self.renderer.AddActor(model.text_actor)
            
            # Set initial visibility based on checkbox
            if hasattr(self, "cb_link_frames"):
                if model.axes_actor is not None:
                    model.axes_actor.SetVisibility(self.cb_link_frames.isChecked())
                if model.text_actor is not None:
                    model.text_actor.SetVisibility(self.cb_link_frames.isChecked())

        except Exception as e:
            QMessageBox.warning(
                self, "Warning", f"Failed to load model {name}: {str(e)}"
            )

    def clear_models(self):
        """Clear all models from the scene"""
        self.stop_trajectory_playback(reset_to_first=False)
        self.clear_trajectory_data()
        # Remove all actors from the renderer
        for model in self.models:
            self.renderer.RemoveActor(model.actor)
            self.renderer.RemoveActor(model.axes_actor)
            if hasattr(model, 'text_actor') and model.text_actor is not None:
                self.renderer.RemoveActor(model.text_actor)
                
        for model in self.models_collision:
            self.renderer.RemoveActor(model.actor)
            self.renderer.RemoveActor(model.axes_actor)
            if hasattr(model, 'text_actor') and model.text_actor is not None:
                self.renderer.RemoveActor(model.text_actor)

        # Clear the models list
        self.models = []
        self.models_collision = []


        # Clear the combo box and link list
        self.chain_combo.clear()
        self.link_list.clear()
        
        # Clear joint sliders
        self.clear_joint_sliders()
        
        # Clear MDH frames
        for actor in self.mdh_frames_actors:
            self.renderer.RemoveActor(actor)
        self.mdh_frames_actors = []
        
        # Clear MDH text actors
        for text_actor in self.mdh_text_actors:
            self.renderer.RemoveActor(text_actor)
        self.mdh_text_actors = []

        self.clear_joint_axis_overlays()
        
        # Reset selected chain and current URDF file
        self.selected_chain = None
        self.current_urdf_file = None
        self.set_pose_display_values()
        
        # Update current file label
        self.update_current_file_label()

        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def populate_chain_tree(self):
        """Populate the chain combo box and link list"""
        self.chain_combo.clear()
        self.link_list.clear()
        
        # Add each chain to the combo box
        for i, chain in enumerate(self.chains):
            self.chain_combo.addItem(f"Chain {i+1}: {chain['name']}", i)
        
        # Select the first chain by default if available
        if self.chains:
            self.selected_chain_index = 0
            self.selected_chain = self.chains[0]
            self.chain_combo.setCurrentIndex(0)
            self.update_link_list()

    def on_chain_selected(self, index):
        """Handle chain selection from combo box"""
        if index >= 0 and index < len(self.chains):
            self.stop_trajectory_playback(reset_to_first=False)
            self.clear_trajectory_data()
            # Unhighlight all models first
            for model in self.models:
                model.unhighlight()
            
            # Set the selected chain
            self.selected_chain_index = index
            self.selected_chain = self.chains[index]
            
            # Update the link list
            self.update_link_list()
            
            # Update MDH frames if they are currently visible
            if self.cb_mdh_frames.isChecked() and self.current_urdf_file:
                self.create_mdh_frames(self.selected_chain)

            self.update_end_effector_pose_display()
            
            # Update the rendering
            self.vtk_widget.GetRenderWindow().Render()
    
    def update_link_list(self):
        """Update the link list based on the selected chain"""
        self.link_list.clear()
        
        if self.selected_chain:
            # Add links to the list
            for link_name in self.selected_chain['link_names']:
                item = QListWidgetItem(link_name)
                item.setData(Qt.UserRole, link_name)
                self.link_list.addItem(item)
    
    def on_link_selection_changed(self):
        """Handle link selection from list"""
        # Unhighlight all models first
        for model in self.models:
            model.unhighlight()
        
        # Get selected link
        selected_items = self.link_list.selectedItems()
        if selected_items:
            link_name = selected_items[0].data(Qt.UserRole)
            
            # Highlight the selected link
            for model in self.models:
                if model.name == link_name:
                    model.highlight()
                    print(model.link_frame)
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()
        
    def toggle_collision(self, state):
        visible = state == Qt.Checked
        if hasattr(self, "btn_view_collision"):
            self.btn_view_collision.setChecked(visible)
        
        for model in self.models_collision:
            model.actor.SetVisibility(visible)
            if model.axes_actor is not None:
                model.axes_actor.SetVisibility(visible)
            if hasattr(model, 'text_actor') and model.text_actor is not None:
                model.text_actor.SetVisibility(visible)
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def toggle_link_frames(self, state):
        """Toggle visibility of link frames and their text labels"""
        visible = state == Qt.Checked
        if hasattr(self, "btn_view_link_frames"):
            self.btn_view_link_frames.setChecked(visible)
        
        for model in self.models:
            model.axes_actor.SetVisibility(visible)
            if hasattr(model, 'text_actor') and model.text_actor is not None:
                model.text_actor.SetVisibility(visible)
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def toggle_joint_axes(self, state):
        """Toggle visibility of revolute joint axes."""
        visible = state == Qt.Checked
        if hasattr(self, "btn_view_joint_axes"):
            self.btn_view_joint_axes.setChecked(visible)

        if visible:
            if not self.current_urdf_file:
                QMessageBox.warning(self, "Warning", "Please load a URDF file first.")
                self.cb_joint_axes.setChecked(False)
                return
            self.update_joint_axis_overlays()
        else:
            for actor in self.joint_axis_actors:
                actor.SetVisibility(False)
            for text_actor in self.joint_axis_text_actors:
                text_actor.SetVisibility(False)

        self.vtk_widget.GetRenderWindow().Render()

    def toggle_mdh_frames(self, state):
        """Toggle visibility of DH/MDH frames"""
        visible = state == Qt.Checked
        if hasattr(self, "btn_view_dh_frames"):
            self.btn_view_dh_frames.setChecked(visible)
        self.dh_frame_combo.setEnabled(visible)
        self.apply_transparency()
        
        # If we want to show MDH frames
        if visible:
            if not self.current_urdf_file:
                QMessageBox.warning(
                    self, "Warning", "Please load a URDF file first."
                )
                self.cb_mdh_frames.setChecked(False)
                return
            
            if self.selected_chain:
                self.create_mdh_frames(self.selected_chain)
            else:
                QMessageBox.warning(
                    self, "Warning", "Please select a chain first."
                )
                self.cb_mdh_frames.setChecked(False)
                return
        else:
            # Hide MDH frames and text
            for actor in self.mdh_frames_actors:
                actor.SetVisibility(False)
            for text_actor in self.mdh_text_actors:
                text_actor.SetVisibility(False)
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def on_dh_frame_convention_changed(self, *_args):
        self.current_dh_frame_convention = self.dh_frame_combo.currentData()
        if self.cb_mdh_frames.isChecked() and self.selected_chain and self.current_urdf_file:
            self.create_mdh_frames(self.selected_chain)

    def on_frame_visibility_options_changed(self, *_args):
        self.apply_transparency()

    def create_mdh_frames(self, chain):
        """Create DH/MDH frame actors for the selected chain."""
        for actor in self.mdh_frames_actors:
            self.renderer.RemoveActor(actor)
        self.mdh_frames_actors = []
        
        # Clear existing MDH text actors
        for text_actor in self.mdh_text_actors:
            self.renderer.RemoveActor(text_actor)
        self.mdh_text_actors = []
        
        # Create a fresh parser instance to ensure we get the latest data
        parser = URDFParser(self.current_urdf_file)
        
        # Get chain information to ensure we have the latest chain data
        chains, _ = parser.get_chain_info()
        
        # Find the matching chain in the updated chains list
        current_chain = None
        for c in chains:
            if c['name'] == chain['name']:
                current_chain = c
                break
        
        # If we couldn't find a matching chain, use the provided chain
        if current_chain is None:
            current_chain = chain

        frame_transforms = parser.get_visual_dh_frame_transforms(
            current_chain,
            joint_values=self.joint_values,
            convention=self.current_dh_frame_convention,
        )
        frame_prefix = "MDH" if self.current_dh_frame_convention == "mdh" else "DH"
        text_color = (0, 0, 1) if self.current_dh_frame_convention == "mdh" else (0.1, 0.5, 0.1)

        for i, frame in enumerate(frame_transforms):
            axes = vtk.vtkAxesActor()
            axes.SetTotalLength(0.08, 0.08, 0.08)
            axes.SetShaftType(0)
            axes.SetAxisLabels(1)
            axes.SetCylinderRadius(0.025)
            axes.SetConeRadius(0.12)
            axes.SetSphereRadius(0.10)
            for caption in (
                axes.GetXAxisCaptionActor2D(),
                axes.GetYAxisCaptionActor2D(),
                axes.GetZAxisCaptionActor2D(),
            ):
                caption.GetTextActor().SetTextScaleModeToNone()
                caption.GetCaptionTextProperty().SetFontSize(7)
                caption.SetWidth(0.018)
                caption.SetHeight(0.010)
            
            # Create transform
            vtk_transform = vtk.vtkTransform()
            vtk_transform.SetMatrix(frame.flatten())
            axes.SetUserTransform(vtk_transform)
            
            # Add to renderer
            self.renderer.AddActor(axes)
            self.mdh_frames_actors.append(axes)
            
            # Set initial visibility based on checkbox
            axes.SetVisibility(self.cb_mdh_frames.isChecked())
            
            # Create text label for DH/MDH frame
            text_actor = vtk.vtkCaptionActor2D()
            text_actor.SetCaption(f"{frame_prefix}{i}")
            text_actor.GetTextActor().SetTextScaleModeToNone()
            text_actor.GetCaptionTextProperty().SetFontSize(16)
            text_actor.GetCaptionTextProperty().SetColor(*text_color)
            text_actor.GetCaptionTextProperty().SetBold(True)
            text_actor.GetCaptionTextProperty().SetShadow(True)
            
            # Position the text at the end of the z-axis
            z_endpoint = [0, 0, 0.08, 1]
            transformed_point = vtk_transform.TransformPoint(z_endpoint[0], z_endpoint[1], z_endpoint[2])
            text_actor.SetAttachmentPoint(transformed_point[0], transformed_point[1], transformed_point[2])
            
            # Configure the caption
            text_actor.BorderOff()
            text_actor.LeaderOff()
            text_actor.ThreeDimensionalLeaderOff()
            text_actor.SetPadding(2)
            
            # Add to renderer
            self.renderer.AddActor(text_actor)
            self.mdh_text_actors.append(text_actor)
            
            # Set initial visibility based on checkbox
            text_actor.SetVisibility(self.cb_mdh_frames.isChecked())
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def clear_joint_axis_overlays(self):
        for actor in self.joint_axis_actors:
            self.renderer.RemoveActor(actor)
        self.joint_axis_actors = []
        for text_actor in self.joint_axis_text_actors:
            self.renderer.RemoveActor(text_actor)
        self.joint_axis_text_actors = []

    def update_joint_axis_overlays(self, joint_names=None, joint_frames=None, joint_axes=None, joint_types=None):
        """Rebuild revolute joint axis overlays in world coordinates."""
        self.clear_joint_axis_overlays()
        if not self.current_urdf_file:
            return

        if joint_names is None or joint_frames is None or joint_axes is None or joint_types is None:
            parser = URDFParser(self.current_urdf_file)
            (
                _link_names,
                _link_mesh_files,
                _link_mesh_transformations,
                _link_frames,
                _link_colors,
                joint_names,
                joint_frames,
                joint_types,
                joint_axes,
                _joint_parent_links,
                _joint_child_links,
                _collision_mesh_files,
                _collision_mesh_transformations,
            ) = parser.get_robot_info(qs=self.joint_values)

        for joint_name, joint_frame, joint_axis, joint_type in zip(joint_names, joint_frames, joint_axes, joint_types):
            if joint_type != "revolute":
                continue

            origin = np.asarray(joint_frame[:3, 3], dtype=float)
            local_axis = np.asarray(joint_axis, dtype=float)
            norm = np.linalg.norm(local_axis)
            if norm < 1e-9:
                continue
            world_axis = np.asarray(joint_frame[:3, :3], dtype=float) @ (local_axis / norm)
            endpoint = origin + world_axis * 0.14

            line = vtk.vtkLineSource()
            line.SetPoint1(origin.tolist())
            line.SetPoint2(endpoint.tolist())

            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputConnection(line.GetOutputPort())

            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            actor.GetProperty().SetColor(0.95, 0.45, 0.1)
            actor.GetProperty().SetLineWidth(4.0)
            actor.SetVisibility(self.cb_joint_axes.isChecked())
            self.renderer.AddActor(actor)
            self.joint_axis_actors.append(actor)

            text_actor = vtk.vtkCaptionActor2D()
            text_actor.SetCaption(f"{joint_name} axis")
            text_actor.GetTextActor().SetTextScaleModeToNone()
            text_actor.GetCaptionTextProperty().SetFontSize(15)
            text_actor.GetCaptionTextProperty().SetColor(0.95, 0.45, 0.1)
            text_actor.GetCaptionTextProperty().SetBold(True)
            text_actor.SetAttachmentPoint(endpoint[0], endpoint[1], endpoint[2])
            text_actor.BorderOff()
            text_actor.LeaderOff()
            text_actor.ThreeDimensionalLeaderOff()
            text_actor.SetPadding(2)
            text_actor.SetVisibility(self.cb_joint_axes.isChecked())
            self.renderer.AddActor(text_actor)
            self.joint_axis_text_actors.append(text_actor)

    def show_mdh_parameters(self):
        """Show MDH parameters in a dialog"""
        if not self.selected_chain:
            QMessageBox.warning(
                self, "Warning", "Please select a chain first to view MDH parameters."
            )
            return
        
        if not self.current_urdf_file:
            QMessageBox.warning(
                self, "Warning", "Please load a URDF file first. [SHOW MDH]"
            )
            return
        
        # Create a fresh parser instance to ensure we get the latest MDH parameters
        parser = URDFParser(self.current_urdf_file)
        
        # Get chain information to ensure we have the latest chain data
        chains, _ = parser.get_chain_info()
        
        # Find the matching chain in the updated chains list
        current_chain = None
        for chain in chains:
            if chain['name'] == self.selected_chain['name']:
                current_chain = chain
                break
        
        # If we couldn't find a matching chain, use the selected chain
        if current_chain is None:
            current_chain = self.selected_chain
        
        # Get DH parameters using the current chain
        _, _, _, mdh_parameters = parser.get_mdh_parameters(current_chain)
        standard_dh_parameters = parser.get_standard_dh_parameters(current_chain)
        mdh_frames = parser.get_dh_frames(current_chain, convention="mdh")
        standard_dh_frames = parser.get_dh_frames(current_chain, convention="standard")
        mdh_calibration = parser.get_dh_calibration(current_chain, convention="mdh")
        standard_dh_calibration = parser.get_dh_calibration(current_chain, convention="standard")
        chain_joint_data = parser.get_chain_joint_data(current_chain)
        
        # Create and show the DH dialog
        dialog = MDHDialog(
            self,
            current_chain['name'],
            mdh_parameters=mdh_parameters,
            standard_dh_parameters=standard_dh_parameters,
            mdh_frames=mdh_frames,
            standard_dh_frames=standard_dh_frames,
            dh_calibrations={"mdh": mdh_calibration, "standard": standard_dh_calibration},
            chain_joint_data=chain_joint_data,
            language=self.current_language,
        )
        dialog.setModal(False)
        dialog.setAttribute(Qt.WA_DeleteOnClose, True)
        dialog.destroyed.connect(self.on_dh_tools_window_closed)

        if self.dh_tools_window is not None:
            try:
                self.dh_tools_window.close()
            except Exception:
                pass

        self.dh_tools_window = dialog
        self.dh_tools_window.show()
        self.dh_tools_window.raise_()
        self.dh_tools_window.activateWindow()

    def on_dh_tools_window_closed(self, *_args):
        self.dh_tools_window = None

    def show_dh_conversion_dialog(self):
        """Open the DH/URDF conversion dialog."""
        if self.dh_conversion_window is not None:
            try:
                if sip.isdeleted(self.dh_conversion_window):
                    self.dh_conversion_window = None
            except Exception:
                self.dh_conversion_window = None
        if self.dh_conversion_window is None:
            self.dh_conversion_window = DHConversionDialog(
                parent=self,
                current_urdf_file=self.current_urdf_file,
                language=self.current_language,
            )
            self.dh_conversion_window.setModal(False)
            self.dh_conversion_window.setAttribute(Qt.WA_DeleteOnClose, True)
            self.dh_conversion_window.destroyed.connect(self.on_dh_conversion_window_closed)
        else:
            self.dh_conversion_window.current_language = self.current_language
            self.dh_conversion_window.current_urdf_file = self.current_urdf_file
            if self.current_urdf_file:
                self.dh_conversion_window.urdf_path_edit.setText(self.current_urdf_file)
        self.dh_conversion_window.show()
        self.dh_conversion_window.raise_()
        self.dh_conversion_window.activateWindow()

    def on_dh_conversion_window_closed(self, *_args):
        self.dh_conversion_window = None

    def open_set_joints_dialog(self):
        """Open a dialog to input joint angles and apply them to the robot and sliders."""
        if not self.revolute_joints:
            QMessageBox.warning(self, "Warning", "No revolute joints available. Load a URDF first.")
            return
        
        dialog = QDialog(self)
        dialog.setWindowTitle("Set Joints")
        vbox = QVBoxLayout(dialog)
        
        vbox.addWidget(QLabel("Enter joint angles (comma or space separated):"))
        angles_edit = QLineEdit()
        # Pre-fill with current values in currently selected unit for convenience
        try:
            current_vals = []
            for val in (self.joint_values if self.joint_values else [0.0] * len(self.revolute_joints)):
                if self.display_in_degrees:
                    current_vals.append(f"{val * 180.0 / math.pi:.2f}")
                else:
                    current_vals.append(f"{val:.2f}")
            angles_edit.setText(", ".join(current_vals))
        except Exception:
            pass
        vbox.addWidget(angles_edit)
        
        units_row = QHBoxLayout()
        units_row.addWidget(QLabel("Units:"))
        units_combo = QComboBox()
        units_combo.addItems(["rad", "deg"])
        units_combo.setCurrentText("deg" if self.display_in_degrees else "rad")
        units_row.addWidget(units_combo)
        units_row.addStretch(1)
        vbox.addLayout(units_row)
        
        buttons_row = QHBoxLayout()
        btn_apply = QPushButton("Apply")
        btn_cancel = QPushButton("Cancel")
        buttons_row.addStretch(1)
        buttons_row.addWidget(btn_cancel)
        buttons_row.addWidget(btn_apply)
        vbox.addLayout(buttons_row)
        
        def parse_and_apply():
            raw = angles_edit.text().strip()
            if not raw:
                QMessageBox.warning(dialog, "Warning", "Please input angles.")
                return
            # Support comma or whitespace separated values
            tokens = raw.replace(",", " ").split()
            try:
                vals = [float(t) for t in tokens]
            except ValueError:
                QMessageBox.critical(dialog, "Error", "Invalid number in input list.")
                return
            n = len(self.revolute_joints)
            if len(vals) != n:
                QMessageBox.warning(dialog, "Warning", f"Expected {n} values, got {len(vals)}.")
                return
            # Convert to radians if needed
            if units_combo.currentText() == "deg":
                vals = [v * math.pi / 180.0 for v in vals]
            
            # Apply to internal values and sliders (clamped to slider range)
            # Avoid excessive re-render by blocking signals and updating once
            for i, rad in enumerate(vals):
                self.joint_values[i] = rad
                target = int(round(rad * 100.0))
                slider = self.joint_sliders[i]
                clamped = max(slider.minimum(), min(slider.maximum(), target))
                was_blocked = slider.blockSignals(True)
                slider.setValue(clamped)
                slider.blockSignals(was_blocked)
            
            # Refresh labels and model once
            self.update_all_joint_value_labels()
            self.update_model_with_joint_angles()
            dialog.accept()
        
        btn_apply.clicked.connect(parse_and_apply)
        btn_cancel.clicked.connect(dialog.reject)
        dialog.exec_()

    def load_trajectory_file(self):
        """Load a joint-space or TCP-space trajectory from CSV."""
        if not self.current_urdf_file or not self.selected_chain or not self.revolute_joints:
            QMessageBox.warning(
                self,
                self.tr_text("Warning", "警告"),
                self.tr_text("Please load a URDF and select a valid chain first.", "请先加载 URDF 并选择有效链。"),
            )
            return

        filename, _ = QFileDialog.getOpenFileName(
            self,
            self.tr_text("Open Trajectory File", "打开轨迹文件"),
            "",
            "CSV Files (*.csv)",
        )
        if not filename:
            return

        try:
            parser = URDFParser(self.current_urdf_file)
            chain_joint_data = parser.get_chain_joint_data(self.selected_chain)
            rows, headers = self._read_csv_rows(filename)
            if not rows:
                raise ValueError(self.tr_text("Trajectory file is empty.", "轨迹文件为空。"))

            joint_names = [joint["name"] for joint in self.revolute_joints]
            joint_count = len(joint_names)
            mode, frames, times = self._parse_trajectory_rows(rows, headers, joint_names, chain_joint_data)
        except Exception as exc:
            QMessageBox.critical(
                self,
                self.tr_text("Trajectory Error", "轨迹错误"),
                self.tr_text(f"Failed to load trajectory:\n{exc}", f"加载轨迹失败：\n{exc}"),
            )
            return

        self.trajectory_frames = frames
        self.trajectory_times = times
        self.trajectory_index = 0
        self.trajectory_mode = mode
        self.trajectory_playing = False
        self.trajectory_slider.setEnabled(True)
        self.trajectory_slider.setMaximum(max(0, len(frames) - 1))
        self.trajectory_slider.setValue(0)
        self.btn_play_trajectory.setText(self.tr_text("Play", "播放"))
        mode_label = self.tr_text("joint", "关节") if mode == "joint" else self.tr_text("tcp", "末端")
        status = self.tr_text(
            f"Loaded {mode_label} trajectory with {len(frames)} frames.",
            f"已加载{mode_label}轨迹，共 {len(frames)} 帧。",
        )
        self.trajectory_status.setText(status)
        self.apply_trajectory_frame(0)

    def _read_csv_rows(self, filename):
        with open(filename, "r", encoding="utf-8-sig", newline="") as f:
            sample = f.read(2048)
            f.seek(0)
            try:
                has_header = csv.Sniffer().has_header(sample)
            except csv.Error:
                has_header = False
            if has_header:
                reader = csv.DictReader(f)
                headers = reader.fieldnames or []
                rows = [row for row in reader if any((value or "").strip() for value in row.values())]
                return rows, headers

            reader = csv.reader(f)
            rows = [row for row in reader if any(cell.strip() for cell in row)]
            return rows, None

    def _parse_trajectory_rows(self, rows, headers, joint_names, chain_joint_data):
        if headers:
            lower_headers = [h.strip().lower() for h in headers]
            header_map = {h.strip().lower(): h for h in headers}
            if {"x", "y", "z"}.issubset(lower_headers):
                return self._parse_tcp_trajectory_dict(rows, header_map, chain_joint_data)
            if any(name.lower() in lower_headers for name in joint_names) or any(h.startswith("q") for h in lower_headers):
                return self._parse_joint_trajectory_dict(rows, header_map, joint_names)
            raise ValueError(self.tr_text("Unsupported CSV header format.", "不支持的 CSV 表头格式。"))

        col_count = len(rows[0])
        if col_count in (len(joint_names), len(joint_names) + 1):
            return self._parse_joint_trajectory_list(rows, len(joint_names))
        if col_count in (3, 6, 4, 7):
            return self._parse_tcp_trajectory_list(rows, chain_joint_data)
        raise ValueError(self.tr_text("Unable to infer trajectory type from CSV.", "无法从 CSV 自动判断轨迹类型。"))

    def _parse_joint_trajectory_dict(self, rows, header_map, joint_names):
        time_key = next((header_map[k] for k in ("t", "time", "timestamp") if k in header_map), None)
        frames = []
        times = [] if time_key else None
        resolved_keys = []
        for i, joint_name in enumerate(joint_names):
            key = None
            if joint_name.lower() in header_map:
                key = header_map[joint_name.lower()]
            elif f"q{i+1}" in header_map:
                key = header_map[f"q{i+1}"]
            else:
                raise ValueError(
                    self.tr_text(
                        f"Missing joint column for {joint_name}.",
                        f"缺少关节列：{joint_name}",
                    )
                )
            resolved_keys.append(key)
        for row in rows:
            frames.append(np.array([float(row[key]) for key in resolved_keys], dtype=float))
            if time_key:
                times.append(float(row[time_key]))
        return "joint", frames, times

    def _parse_joint_trajectory_list(self, rows, joint_count):
        frames = []
        times = [] if len(rows[0]) == joint_count + 1 else None
        for row in rows:
            values = [float(cell) for cell in row]
            if times is not None:
                times.append(values[0])
                values = values[1:]
            frames.append(np.array(values[:joint_count], dtype=float))
        return "joint", frames, times

    def _parse_tcp_trajectory_dict(self, rows, header_map, chain_joint_data):
        time_key = next((header_map[k] for k in ("t", "time", "timestamp") if k in header_map), None)
        roll_key = header_map.get("roll")
        pitch_key = header_map.get("pitch")
        yaw_key = header_map.get("yaw")
        frames = []
        times = [] if time_key else None
        q_guess = np.array(self.joint_values if self.joint_values else [0.0] * len(self.revolute_joints), dtype=float)
        for row in rows:
            xyz = [float(row[header_map[axis]]) for axis in ("x", "y", "z")]
            rpy = [
                float(row[roll_key]) if roll_key else 0.0,
                float(row[pitch_key]) if pitch_key else 0.0,
                float(row[yaw_key]) if yaw_key else 0.0,
            ]
            target_T = self._target_transform(xyz, rpy)
            q_guess = self.inverse_kinematics_chain(target_T, chain_joint_data, q0=q_guess)
            frames.append(q_guess.copy())
            if time_key:
                times.append(float(row[time_key]))
        return "tcp", frames, times

    def _parse_tcp_trajectory_list(self, rows, chain_joint_data):
        frames = []
        q_guess = np.array(self.joint_values if self.joint_values else [0.0] * len(self.revolute_joints), dtype=float)
        time_mode = len(rows[0]) in (4, 7)
        times = [] if time_mode else None
        for row in rows:
            values = [float(cell) for cell in row]
            if time_mode:
                times.append(values[0])
                values = values[1:]
            xyz = values[:3]
            rpy = values[3:6] if len(values) >= 6 else [0.0, 0.0, 0.0]
            target_T = self._target_transform(xyz, rpy)
            q_guess = self.inverse_kinematics_chain(target_T, chain_joint_data, q0=q_guess)
            frames.append(q_guess.copy())
        return "tcp", frames, times

    def _target_transform(self, xyz, rpy):
        T = np.eye(4, dtype=float)
        T[:3, :3] = self.rotation_from_rpy(rpy)
        T[:3, 3] = np.asarray(xyz, dtype=float)
        return T

    def toggle_trajectory_playback(self):
        if not self.trajectory_frames:
            QMessageBox.information(
                self,
                self.tr_text("No Trajectory", "没有轨迹"),
                self.tr_text("Please load a trajectory first.", "请先加载轨迹。"),
            )
            return
        if not self.trajectory_playing and self.trajectory_index >= len(self.trajectory_frames) - 1:
            self.apply_trajectory_frame(0)
        self.trajectory_playing = not self.trajectory_playing
        self.btn_play_trajectory.setText(self.tr_text("Pause", "暂停") if self.trajectory_playing else self.tr_text("Play", "播放"))
        if self.trajectory_playing:
            self.schedule_next_trajectory_step(0)
        else:
            self.trajectory_timer.stop()

    def stop_trajectory_playback(self, reset_to_first=True):
        self.trajectory_timer.stop()
        self.trajectory_playing = False
        self.btn_play_trajectory.setText(self.tr_text("Play", "播放"))
        if reset_to_first and self.trajectory_frames:
            self.trajectory_index = 0
            self.apply_trajectory_frame(0)

    def schedule_next_trajectory_step(self, fallback_ms=50):
        if not self.trajectory_playing:
            return
        delay_ms = fallback_ms
        if self.trajectory_times and self.trajectory_index < len(self.trajectory_times) - 1:
            dt = max(0.0, self.trajectory_times[self.trajectory_index + 1] - self.trajectory_times[self.trajectory_index])
            delay_ms = max(1, int(round(dt * 1000.0)))
        self.trajectory_timer.start(delay_ms)

    def advance_trajectory_frame(self):
        if not self.trajectory_playing or not self.trajectory_frames:
            return
        next_index = self.trajectory_index + 1
        if next_index >= len(self.trajectory_frames):
            self.trajectory_playing = False
            self.btn_play_trajectory.setText(self.tr_text("Play", "播放"))
            return
        self.apply_trajectory_frame(next_index)
        self.schedule_next_trajectory_step()

    def apply_trajectory_frame(self, index):
        if not self.trajectory_frames:
            return
        index = max(0, min(index, len(self.trajectory_frames) - 1))
        self.trajectory_index = index
        self.apply_joint_values(self.trajectory_frames[index])
        blocked = self.trajectory_slider.blockSignals(True)
        self.trajectory_slider.setValue(index)
        self.trajectory_slider.blockSignals(blocked)
        self.trajectory_frame_label.setText(
            self.tr_text(f"Frame: {index + 1} / {len(self.trajectory_frames)}", f"帧：{index + 1} / {len(self.trajectory_frames)}")
        )

    def on_trajectory_slider_changed(self, value):
        if not self.trajectory_frames:
            return
        self.apply_trajectory_frame(value)

    def clear_trajectory_data(self):
        self.trajectory_frames = []
        self.trajectory_times = None
        self.trajectory_index = 0
        self.trajectory_mode = None
        self.trajectory_playing = False
        if hasattr(self, "trajectory_slider"):
            blocked = self.trajectory_slider.blockSignals(True)
            self.trajectory_slider.setEnabled(False)
            self.trajectory_slider.setMaximum(0)
            self.trajectory_slider.setValue(0)
            self.trajectory_slider.blockSignals(blocked)
        if hasattr(self, "trajectory_status"):
            self.trajectory_status.setText(self.tr_text("No trajectory loaded", "尚未加载轨迹"))
        if hasattr(self, "trajectory_frame_label"):
            self.trajectory_frame_label.setText(self.tr_text("Frame: 0 / 0", "帧：0 / 0"))

    def rotation_to_rpy(self, rotation_matrix):
        """
        功能：
            把旋转矩阵转换成 ZYX 顺序的 RPY 角。

        参数：
            rotation_matrix (np.ndarray): 3x3 旋转矩阵。

        返回值：
            np.ndarray: 长度为 3 的 `[roll, pitch, yaw]`，单位为弧度。

        处理流程：
            1. 先根据矩阵第一列估计是否接近奇异位姿
            2. 非奇异时按常规 ZYX 欧拉角反解
            3. 奇异时固定 roll=0，优先选择更稳定的显示解

        注意事项：
            - 欧拉角不是唯一解
            - 本函数的目标是“稳定显示”，不是构造唯一物理真值
        """
        sy = math.sqrt(rotation_matrix[0, 0] ** 2 + rotation_matrix[1, 0] ** 2)
        singular = sy < 1e-4
        if not singular:
            roll = math.atan2(rotation_matrix[2, 1], rotation_matrix[2, 2])
            pitch = math.atan2(-rotation_matrix[2, 0], sy)
            yaw = math.atan2(rotation_matrix[1, 0], rotation_matrix[0, 0])
        else:
            pitch = math.atan2(-rotation_matrix[2, 0], sy)
            # At gimbal lock the decomposition is non-unique. Prefer a canonical
            # display with roll fixed to zero so the shown RX/RY/RZ stay stable.
            roll = 0.0
            yaw = math.atan2(-rotation_matrix[0, 1], rotation_matrix[1, 1])
        return np.array([roll, pitch, yaw], dtype=float)

    def set_pose_display_values(self, values=None):
        """刷新右上角 `TCP Pose` 卡片里的所有文本值。"""
        defaults = {
            "X": "0.000",
            "Y": "0.000",
            "Z": "0.000",
            "O1": "0.000",
            "O2": "0.000",
            "O3": "0.000",
            "O4": "0.000",
        }
        if values:
            defaults.update(values)
        for field_name, text in defaults.items():
            if field_name in self.pose_value_edits:
                self.pose_value_edits[field_name].setText(text)

    def format_angular_value(self, angle_radians, include_unit=False, precision=2):
        """统一格式化角度，并把结果约束到较稳定的显示范围内。"""
        if self.display_in_degrees:
            value = ((angle_radians * 180.0 / math.pi) + 180.0) % 360.0 - 180.0
            if value >= 180.0 - 0.5 * (10 ** (-precision)):
                value = -180.0
            return f"{value:.{precision}f} deg" if include_unit else f"{value:.{precision}f}"
        value = (angle_radians + math.pi) % (2.0 * math.pi) - math.pi
        if value >= math.pi - 0.5 * (10 ** (-precision)):
            value = -math.pi
        return f"{value:.{precision}f} rad" if include_unit else f"{value:.{precision}f}"

    def update_pose_unit_labels(self):
        """根据姿态显示模式刷新右上角标签和单位。"""
        angular_unit = "deg" if self.display_in_degrees else "rad"
        labels = {
            "rpy": {"O1": "RX", "O2": "RY", "O3": "RZ", "O4": ""},
            "quaternion": {"O1": "QX", "O2": "QY", "O3": "QZ", "O4": "QW"},
            "axis_angle": {"O1": "AX", "O2": "AY", "O3": "AZ", "O4": "ANG"},
        }
        units = {
            "rpy": {"O1": angular_unit, "O2": angular_unit, "O3": angular_unit, "O4": ""},
            "quaternion": {"O1": "", "O2": "", "O3": "", "O4": ""},
            "axis_angle": {"O1": "", "O2": "", "O3": "", "O4": angular_unit},
        }
        current_labels = labels.get(self.orientation_display_mode, labels["rpy"])
        current_units = units.get(self.orientation_display_mode, units["rpy"])
        visible_orientation_fields = {"O1", "O2", "O3"} if self.orientation_display_mode == "rpy" else {"O1", "O2", "O3", "O4"}
        for field_name, label_widget in self.pose_field_labels.items():
            if field_name in ("X", "Y", "Z"):
                label_widget.setText(field_name)
                self.pose_unit_labels[field_name].setText("mm")
                self.pose_field_containers[field_name].setVisible(True)
            else:
                label_widget.setText(current_labels.get(field_name, ""))
                self.pose_unit_labels[field_name].setText(current_units.get(field_name, ""))
                self.pose_field_containers[field_name].setVisible(field_name in visible_orientation_fields)

    def get_selected_chain_joint_values(self):
        if not self.selected_chain:
            return np.zeros(0, dtype=float)
        joint_values_by_name = {
            joint["name"]: self.joint_values[i]
            for i, joint in enumerate(self.revolute_joints)
            if i < len(self.joint_values)
        }
        chain_values = []
        for joint_name, joint_type in zip(
            self.selected_chain["joint_names"],
            self.selected_chain["joint_types"],
        ):
            if joint_type == "revolute":
                chain_values.append(joint_values_by_name.get(joint_name, 0.0))
        return np.asarray(chain_values, dtype=float)

    def rotation_to_quaternion(self, rotation_matrix):
        """把旋转矩阵转换为 `[qx, qy, qz, qw]` 顺序的四元数。"""
        trace = np.trace(rotation_matrix)
        if trace > 0.0:
            s = math.sqrt(trace + 1.0) * 2.0
            qw = 0.25 * s
            qx = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
            qy = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
            qz = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
        else:
            diag = np.diag(rotation_matrix)
            idx = int(np.argmax(diag))
            if idx == 0:
                s = math.sqrt(1.0 + rotation_matrix[0, 0] - rotation_matrix[1, 1] - rotation_matrix[2, 2]) * 2.0
                qw = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
                qx = 0.25 * s
                qy = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                qz = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
            elif idx == 1:
                s = math.sqrt(1.0 + rotation_matrix[1, 1] - rotation_matrix[0, 0] - rotation_matrix[2, 2]) * 2.0
                qw = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
                qx = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                qy = 0.25 * s
                qz = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
            else:
                s = math.sqrt(1.0 + rotation_matrix[2, 2] - rotation_matrix[0, 0] - rotation_matrix[1, 1]) * 2.0
                qw = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
                qx = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
                qy = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
                qz = 0.25 * s
        quat = np.array([qx, qy, qz, qw], dtype=float)
        norm = np.linalg.norm(quat)
        if norm > 0.0:
            quat = quat / norm
        return quat

    def rotation_to_axis_angle(self, rotation_matrix):
        """把旋转矩阵转换为轴角表示 `(axis, angle)`。"""
        quat = self.rotation_to_quaternion(rotation_matrix)
        qx, qy, qz, qw = quat
        qw = max(-1.0, min(1.0, qw))
        angle = 2.0 * math.acos(qw)
        sin_half = math.sqrt(max(0.0, 1.0 - qw * qw))
        if sin_half < 1e-8:
            axis = np.array([1.0, 0.0, 0.0], dtype=float)
            angle = 0.0
        else:
            axis = np.array([qx, qy, qz], dtype=float) / sin_half
        return axis, angle

    def get_orientation_display_values(self, rotation_matrix):
        """根据当前姿态显示模式，生成姿态区文本。"""
        if self.orientation_display_mode == "quaternion":
            qx, qy, qz, qw = self.rotation_to_quaternion(rotation_matrix)
            return {
                "O1": f"{qx:.4f}",
                "O2": f"{qy:.4f}",
                "O3": f"{qz:.4f}",
                "O4": f"{qw:.4f}",
            }
        if self.orientation_display_mode == "axis_angle":
            axis, angle = self.rotation_to_axis_angle(rotation_matrix)
            return {
                "O1": f"{axis[0]:.4f}",
                "O2": f"{axis[1]:.4f}",
                "O3": f"{axis[2]:.4f}",
                "O4": self.format_angular_value(angle, precision=3),
            }
        orientation_rpy = self.rotation_to_rpy(rotation_matrix)
        return {
            "O1": self.format_angular_value(orientation_rpy[0], precision=3),
            "O2": self.format_angular_value(orientation_rpy[1], precision=3),
            "O3": self.format_angular_value(orientation_rpy[2], precision=3),
            "O4": "0.000",
        }

    def update_end_effector_pose_display(self):
        """
        功能：
            计算并刷新当前链末端相对基座的位姿显示。

        参数：
            无。

        返回值：
            无。

        处理流程：
            1. 根据当前 URDF 和当前链提取链上关节数据
            2. 根据当前关节角执行链式正运动学
            3. 从齐次变换矩阵中提取位置和姿态
            4. 按当前显示模式格式化到右上角 `TCP Pose`

        注意事项：
            - 位置显示当前统一使用 `mm`
            - 姿态显示支持 `RPY / Quaternion / Axis-Angle`
            - 若链或模型未加载，则会回退到默认显示值
        """
        if not self.current_urdf_file or not self.selected_chain:
            self.set_pose_display_values()
            return

        try:
            parser = URDFParser(self.current_urdf_file)
            chain_joint_data = parser.get_chain_joint_data(self.selected_chain)
            q = self.get_selected_chain_joint_values()
            tcp_transform = self.forward_kinematics_chain(chain_joint_data, q)
            position_mm = tcp_transform[:3, 3] * 1000.0
            self.set_pose_display_values(
                {
                    "X": f"{position_mm[0]:.3f}",
                    "Y": f"{position_mm[1]:.3f}",
                    "Z": f"{position_mm[2]:.3f}",
                    **self.get_orientation_display_values(tcp_transform[:3, :3]),
                }
            )
        except Exception:
            self.set_pose_display_values()

    def apply_joint_values(self, values):
        values = np.asarray(values, dtype=float)
        if len(values) != len(self.revolute_joints):
            raise ValueError(
                self.tr_text(
                    f"Expected {len(self.revolute_joints)} joint values, got {len(values)}.",
                    f"期望 {len(self.revolute_joints)} 个关节值，实际得到 {len(values)} 个。",
                )
            )
        for i, rad in enumerate(values):
            self.joint_values[i] = float(rad)
            target = int(round(float(rad) * 100.0))
            slider = self.joint_sliders[i]
            clamped = max(slider.minimum(), min(slider.maximum(), target))
            was_blocked = slider.blockSignals(True)
            slider.setValue(clamped)
            slider.blockSignals(was_blocked)
        self.update_all_joint_value_labels()
        self.update_model_with_joint_angles()

    def rotation_from_rpy(self, rpy):
        roll, pitch, yaw = rpy
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
        return rz @ ry @ rx

    def origin_transform(self, xyz, rpy):
        T = np.eye(4, dtype=float)
        T[:3, :3] = self.rotation_from_rpy(rpy)
        T[:3, 3] = np.array(xyz, dtype=float)
        return T

    def axis_rotation(self, axis, theta):
        axis = np.array(axis, dtype=float)
        norm = np.linalg.norm(axis)
        if norm == 0:
            return np.eye(4, dtype=float)
        axis = axis / norm
        x, y, z = axis
        c, s = np.cos(theta), np.sin(theta)
        C = 1.0 - c
        R = np.array([
            [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
        ], dtype=float)
        T = np.eye(4, dtype=float)
        T[:3, :3] = R
        return T

    def forward_kinematics_chain(self, chain_joint_data, q):
        q = np.asarray(q, dtype=float)
        T = np.eye(4, dtype=float)
        q_idx = 0
        for joint in chain_joint_data:
            T = T @ self.origin_transform(joint["xyz"], joint["rpy"])
            if joint["type"] == "revolute":
                T = T @ self.axis_rotation(joint["axis"], q[q_idx])
                q_idx += 1
        return T

    def pose_error(self, target_T, current_T):
        pos_err = target_T[:3, 3] - current_T[:3, 3]
        R_err = target_T[:3, :3] @ current_T[:3, :3].T
        rot_err = 0.5 * np.array([
            R_err[2, 1] - R_err[1, 2],
            R_err[0, 2] - R_err[2, 0],
            R_err[1, 0] - R_err[0, 1],
        ], dtype=float)
        return np.concatenate([pos_err, rot_err])

    def numerical_jacobian_chain(self, chain_joint_data, q, eps=1e-6):
        q = np.asarray(q, dtype=float)
        J = np.zeros((6, len(q)), dtype=float)
        T0 = self.forward_kinematics_chain(chain_joint_data, q)
        for i in range(len(q)):
            dq = np.zeros_like(q)
            dq[i] = eps
            T1 = self.forward_kinematics_chain(chain_joint_data, q + dq)
            J[:, i] = self.pose_error(T1, T0) / eps
        return J

    def inverse_kinematics_chain(self, target_T, chain_joint_data, q0=None, max_iters=200, tol=1e-6, damping=1e-4):
        dof = sum(1 for joint in chain_joint_data if joint["type"] == "revolute")
        q = np.zeros(dof, dtype=float) if q0 is None else np.array(q0, dtype=float)
        for _ in range(max_iters):
            T = self.forward_kinematics_chain(chain_joint_data, q)
            err = self.pose_error(target_T, T)
            if np.linalg.norm(err) < tol:
                return q
            J = self.numerical_jacobian_chain(chain_joint_data, q)
            dq = np.linalg.solve(J.T @ J + damping * np.eye(len(q)), J.T @ err)
            q = q + dq
            q = np.clip(q, -math.pi, math.pi)
            if np.linalg.norm(dq) < tol:
                return q
        raise ValueError(self.tr_text("IK did not converge for one trajectory point.", "某个轨迹点的逆运动学未收敛。"))

    def apply_transparency(self):
        """Apply transparency to virtual loaded models"""
        transparency = self.get_effective_visual_opacity()
        xray_enabled = (
            hasattr(self, "cb_mdh_frames")
            and self.cb_mdh_frames.isChecked()
            and hasattr(self, "cb_xray_frames")
            and self.cb_xray_frames.isChecked()
        )
        for model in self.models:
            model.set_transparency(transparency)
            model.set_xray_mode(xray_enabled)
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()

    def get_effective_visual_opacity(self):
        """Combine manual transparency with x-ray mode when DH frames are visible."""
        transparency = self.transparency_slider.value() / 100.0
        xray_enabled = (
            hasattr(self, "cb_mdh_frames")
            and self.cb_mdh_frames.isChecked()
            and hasattr(self, "cb_xray_frames")
            and self.cb_xray_frames.isChecked()
        )
        if xray_enabled:
            return min(transparency, 0.10)
        return transparency

    def create_joint_sliders(self):
        """
        功能：
            根据当前 URDF 中的转动关节，动态创建右侧关节滑条。

        参数：
            无。

        返回值：
            无。

        处理流程：
            1. 清理旧滑条
            2. 初始化关节角数组
            3. 为每个转动关节创建一张滑条卡片
            4. 绑定滑条值变化与模型刷新逻辑

        注意事项：
            - 滑条内部值始终按弧度编码
            - 文本显示是否转成角度由全局单位选项控制
        """
        # Clear existing sliders
        self.clear_joint_sliders()
        
        # Initialize joint values array with zeros
        self.joint_values = [0.0] * len(self.revolute_joints)
        self.joint_value_labels = []
        
        # Create a slider for each revolute joint
        for i, joint in enumerate(self.revolute_joints):
            # Create a compact card for this joint
            joint_box = QWidget()
            joint_box.setObjectName("JointCard")
            joint_box_layout = QVBoxLayout(joint_box)
            joint_box_layout.setContentsMargins(12, 10, 12, 10)
            joint_box_layout.setSpacing(6)

            joint_title = QLabel(joint['name'])
            joint_title.setObjectName("JointCardTitle")
            joint_box_layout.addWidget(joint_title)
            
            # Create a horizontal layout for slider and value label
            slider_layout = QHBoxLayout()
            slider_layout.setContentsMargins(0, 0, 0, 0)
            slider_layout.setSpacing(8)
            
            # Create a slider
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(-314)  # -π in hundredths
            slider.setMaximum(314)   # π in hundredths
            slider.setValue(0)       # Default to 0
            slider.setTickPosition(QSlider.NoTicks)
            slider.setTickInterval(157)  # π/2 in hundredths
            slider.setMaximumHeight(22)
            
            # Create a label to show the current value
            value_label = QLabel(self.format_angle(0.0))
            value_label.setMinimumWidth(58)
            value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)  # Right-align the text
            
            # Connect the slider to update function
            slider.valueChanged.connect(lambda val, idx=i, label=value_label: self.update_joint_angle(val, idx, label))
            
            # Add slider and label to the horizontal layout
            slider_layout.addWidget(slider, 1)  # Give slider a stretch factor of 1
            slider_layout.addWidget(value_label)
            
            # Add the horizontal layout to the joint box
            joint_box_layout.addLayout(slider_layout)
            
            # Add the joint box to the joint layout
            self.joint_layout.addWidget(joint_box)
            
            # Store the slider for later access
            self.joint_sliders.append(slider)
            self.joint_value_labels.append(value_label)
    
    def clear_joint_sliders(self):
        """Clear all joint sliders"""
        # Clear the joint values
        self.joint_values = []
        
        # Clear the sliders list
        self.joint_sliders = []
        self.joint_value_labels = []
        
        # Remove all widgets from the joint layout
        if hasattr(self, 'joint_layout'):
            while self.joint_layout.count():
                item = self.joint_layout.takeAt(0)
                widget = item.widget()
                if widget:
                    widget.deleteLater()
    
    def update_joint_angle(self, value, index, label):
        """Update joint angle when slider is moved"""
        # Convert slider value to radians (from hundredths)
        angle = value / 100.0
        
        # Update the label
        label.setText(self.format_angle(angle))
        
        # Store the value
        self.joint_values[index] = angle
        
        # Update the model
        self.update_model_with_joint_angles()

    def on_units_changed(self, text):
        """Handle units toggle between radians and degrees for display."""
        self.display_in_degrees = (text == "deg")
        self.update_all_joint_value_labels()
        self.update_pose_unit_labels()
        self.update_end_effector_pose_display()

    def on_orientation_mode_changed(self, *_args):
        combo = self._qt_alive("tcp_orientation_mode_combo")
        if combo is not None:
            self.orientation_display_mode = combo.currentData()
        self.update_pose_unit_labels()
        self.update_end_effector_pose_display()

    def format_angle(self, angle_radians):
        """Format angle for display according to current unit setting."""
        return self.format_angular_value(angle_radians, include_unit=True, precision=2)

    def update_all_joint_value_labels(self):
        """Refresh all joint labels to current unit."""
        for i, label in enumerate(self.joint_value_labels):
            if i < len(self.joint_values):
                label.setText(self.format_angle(self.joint_values[i]))
    
    def reset_joints(self):
        """Reset all joints to zero position"""
        if not self.joint_sliders or not self.joint_values:
            return
            
        # Set all sliders to zero
        for i, slider in enumerate(self.joint_sliders):
            slider.setValue(0)
        
        # Update the model
        self.update_model_with_joint_angles()
    
    def randomize_joints(self):
        """Set all joints to random values"""
        if not self.joint_sliders or not self.joint_values:
            return
            
        # Set all sliders to random values between min and max
        for i, slider in enumerate(self.joint_sliders):
            random_value = np.random.randint(slider.minimum(), slider.maximum())
            slider.setValue(random_value)
        
        # Update the model
        self.update_model_with_joint_angles()
    
    def update_model_with_joint_angles(self):
        """
        功能：
            根据当前关节角刷新三维模型、叠加显示和末端位姿。

        参数：
            无。

        返回值：
            无。

        处理流程：
            1. 用当前关节角重新请求解析器输出机器人快照
            2. 更新 visual 与 collision 模型的变换
            3. 更新坐标轴、文本标注和叠加层
            4. 更新末端位姿显示
            5. 触发 VTK 渲染

        注意事项：
            - 这是关节滑条、轨迹播放、批量输入姿态等功能的公共刷新入口
            - 如果这里的映射顺序出错，模型显示和末端位姿都会一起出错
        """
        if not self.current_urdf_file:
            return
        
        # Create a fresh parser instance
        parser = URDFParser(self.current_urdf_file)
        
        # Get updated robot info with joint angles
        (link_names,
        link_mesh_files,
        link_mesh_transformations,
        link_frames,
        link_colors,
        joint_names,
        joint_frames,
        joint_types,
        joint_axes,
        joint_parent_links,
        joint_child_links,
        collision_mesh_files,
        collision_mesh_transformations,
        ) = parser.get_robot_info(qs=self.joint_values)
        
        # Update existing models with new transformations
        for i, model in enumerate(self.models):
            if i < len(link_names) and model.name == link_names[i]:
                # Update mesh transformation
                model.apply_transform(link_mesh_transformations[i])
                
                # Update axes and text actors
                if model.axes_actor:
                    vtk_transform = vtk.vtkTransform()
                    vtk_transform.SetMatrix(link_frames[i].flatten())
                    model.axes_actor.SetUserTransform(vtk_transform)
                
                if model.text_actor:
                    # Update text position based on new frame
                    z_endpoint = [0, 0, 0.05, 1]  # Same axis_length as in create_axes_actor
                    vtk_transform = vtk.vtkTransform()
                    vtk_transform.SetMatrix(link_frames[i].flatten())
                    transformed_point = vtk_transform.TransformPoint(z_endpoint[0], z_endpoint[1], z_endpoint[2])
                    model.text_actor.SetAttachmentPoint(transformed_point[0], transformed_point[1], transformed_point[2])
                    
        # Update existing models with new transformations
        for i, model in enumerate(self.models_collision):
            # Update mesh transformation
            model.apply_transform(collision_mesh_transformations[i])
            
            # Update axes and text actors
            if model.axes_actor:
                vtk_transform = vtk.vtkTransform()
                vtk_transform.SetMatrix(collision_mesh_transformations[i].flatten())
                model.axes_actor.SetUserTransform(vtk_transform)
            
            if model.text_actor:
                # Update text position based on new frame
                z_endpoint = [0, 0, 0.05, 1]  # Same axis_length as in create_axes_actor
                vtk_transform = vtk.vtkTransform()
                vtk_transform.SetMatrix(collision_mesh_transformations[i].flatten())
                transformed_point = vtk_transform.TransformPoint(z_endpoint[0], z_endpoint[1], z_endpoint[2])
                model.text_actor.SetAttachmentPoint(transformed_point[0], transformed_point[1], transformed_point[2])
        
        # Update DH/MDH frames if they are visible
        if hasattr(self, 'cb_mdh_frames') and self.cb_mdh_frames.isChecked() and self.selected_chain:
            self.create_mdh_frames(self.selected_chain)

        if hasattr(self, 'cb_joint_axes') and self.cb_joint_axes.isChecked():
            self.update_joint_axis_overlays(
                joint_names=joint_names,
                joint_frames=joint_frames,
                joint_axes=joint_axes,
                joint_types=joint_types,
            )

        self.update_end_effector_pose_display()
        
        # Update the rendering
        self.vtk_widget.GetRenderWindow().Render()
    
    def edit_urdf_file(self, replace_collision=False):
        """Open the current URDF file in the XML editor"""
        if not self.current_urdf_file:
            QMessageBox.warning(
                self, "Warning", "Please load a URDF file first. [Edit]"
            )
            return
        
        # Create and show the XML editor window with update callback
        self.editor = XMLEditor(self.current_urdf_file, self.update_model_from_xml)
        if replace_collision:
            self.editor.replace_collision()
        self.editor.show()
    
    def update_model_from_xml(self, xml_content):
        """Update the model using XML content from the editor"""
        try:
            # Create a temporary file to store the XML content
            
            if '_temp.urdf' not in self.current_urdf_file:
                temp_path = self.current_urdf_file.lower().replace('.urdf', '_temp.urdf')
            else:
                temp_path = self.current_urdf_file.lower()
            
            with open(temp_path, 'w', encoding='utf-8')as temp_file:
                temp_file.write(xml_content)
            
            # Clear previous models
            self.clear_models()
            
            # Parse the URDF from the temporary file
            parser = URDFParser(temp_path)
            
            # Get robot info for visualization
            (link_names,
            link_mesh_files,
            link_mesh_transformations,
            link_frames,
            link_colors,
            joint_names,
            joint_frames,
            joint_types,
            joint_axes,
            joint_parent_links,
            joint_child_links,
            collision_mesh_files,
            collision_mesh_transformations,) = parser.get_robot_info()
            
            # Store revolute joints for slider controls
            self.revolute_joints = []
            for i, joint_type in enumerate(joint_types):
                if joint_type == 'revolute':
                    self.revolute_joints.append({
                        'name': joint_names[i],
                        'index': i,
                        'parent': joint_parent_links[i],
                        'child': joint_child_links[i],
                        'axis': joint_axes[i]
                    })
            
            # Create joint sliders
            self.create_joint_sliders()
            
            # Get chain information
            self.chains, trees = parser.get_chain_info()
            
            # Create models for each link
            for i in range(len(link_names)):
                self.add_urdf_model(
                    link_names[i],
                    link_mesh_files[i],
                    link_mesh_transformations[i],
                    link_frames[i],
                    link_colors[i],
                )
                
            # Create models for each collision link
            for i in range(len(collision_mesh_files)):
                self.add_urdf_model(
                    f"",
                    collision_mesh_files[i],
                    collision_mesh_transformations[i],
                    None,
                    None,
                    model_type='collision'
                )
                
            self.cb_collision.setChecked(True)
            self.transparency_slider.setValue(100)
            
            # Populate the chain tree
            self.populate_chain_tree()

            # Reset camera to show all actors
            # self.renderer.ResetCamera()
            self.vtk_widget.GetRenderWindow().Render()
            
            # Store the temporary file path as the current URDF file
            # This allows further editing and updates
            self.current_urdf_file = temp_path
            self.update_end_effector_pose_display()
            
            # Update current file label
            self.update_current_file_label()
            
        except Exception as e:
            QMessageBox.critical(
                self, "Error", f"Failed to update model from XML: {str(e)}"
            )
    
    def update_current_file_label(self):
        """Update the current file label with the current URDF file path"""
        if self.current_urdf_file:
            # Extract just the filename from the path for cleaner display
            filename = os.path.basename(self.current_urdf_file)
            self.current_file_label.setText(
                self.tr_text(f"Current File: {filename}", f"当前文件：{filename}")
            )
            chain_count = len(self.chains) if self.chains else 0
            joint_count = len(self.revolute_joints) if self.revolute_joints else 0
            self.session_summary.setText(
                self.tr_text(
                    f"Loaded: {filename}\nChains: {chain_count}   Revolute joints: {joint_count}",
                    f"已加载：{filename}\n链数量：{chain_count}   转动关节数：{joint_count}",
                )
            )
        else:
            self.current_file_label.setText(
                self.tr_text("Current File: None", "当前文件：无")
            )
            self.session_summary.setText(
                self.tr_text("No robot loaded yet", "尚未加载机器人")
            )
            
    def decompose_collision_meshes(self):
        """Handle decomposition of collision meshes"""
        if not self.collision_mesh_files:
            QMessageBox.warning(
                self, "Warning", "No collision meshes available. Please load a URDF file first."
            )
            return
        
        # Create and show the decomposition dialog
        dialog = DecompDialog(self, self.collision_mesh_files)
        
        decomposed_mesh_files = dialog.exec_()

        if decomposed_mesh_files is not None:
            self.edit_urdf_file(replace_collision=True)

    
    def closeEvent(self, event):
        """Handle window close event"""
        # Close any open XML editor windows
        if hasattr(self, 'editor') and self.editor is not None:
            self.editor.close()
        
        # Properly clean up the VTK widget
        self.vtk_widget.GetRenderWindow().Finalize()
        self.vtk_widget.close()
        
        # Exit the application
        QApplication.quit()
        
        event.accept()


def main():
    """程序入口：创建 Qt 应用并显示主窗口。"""
    app = QApplication(sys.argv)
    viewer = URDFViewer()
    viewer.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
