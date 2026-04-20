#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
DH / MDH 参数工具窗口。

这个模块负责展示 DH / MDH 参数，并生成 FK / IK / Jacobian / 动力学相关代码。
"""

from PyQt5.QtWidgets import (
    QDialog,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QTextEdit,
    QLabel,
    QSplitter,
    QWidget,
    QGroupBox,
    QFileDialog,
    QMessageBox,
    QApplication,
    QComboBox,
    QSizePolicy,
    QProgressBar,
)
from PyQt5.QtCore import Qt
from PyQt5.QtCore import QObject, QThread, pyqtSignal
from PyQt5.QtGui import QFont, QTextCharFormat, QColor, QSyntaxHighlighter
from PyQt5 import sip

from codegen import (
    dynamic_base_regressor,
    forward_kinematics,
    inverse_kinematics,
    jacobian,
    urdf_numeric_kinematics,
)

import re


class CppSyntaxHighlighter(QSyntaxHighlighter):
    """代码预览区使用的 C / C++ 语法高亮器。"""
    
    def __init__(self, parent=None):
        super().__init__(parent)
        
        # Define highlighting rules
        self.highlighting_rules = []
        
        # Keywords
        keyword_format = QTextCharFormat()
        keyword_format.setForeground(QColor(86, 156, 214))  # Blue
        keyword_format.setFontWeight(QFont.Bold)
        keywords = [
            'auto', 'break', 'case', 'char', 'const', 'continue', 'default',
            'do', 'double', 'else', 'enum', 'extern', 'float', 'for', 'goto',
            'if', 'inline', 'int', 'long', 'register', 'restrict', 'return',
            'short', 'signed', 'sizeof', 'static', 'struct', 'switch', 'typedef',
            'union', 'unsigned', 'void', 'volatile', 'while', 'class', 'namespace',
            'template', 'public', 'private', 'protected', 'using', 'virtual',
            'override', 'final', 'nullptr', 'new', 'delete', 'try', 'catch',
            'throw', 'bool', 'true', 'false', 'std'
        ]
        for keyword in keywords:
            pattern = r'\b' + keyword + r'\b'
            self.highlighting_rules.append((pattern, keyword_format))
        
        # Class names
        class_format = QTextCharFormat()
        class_format.setForeground(QColor(78, 201, 176))  # Cyan
        class_format.setFontWeight(QFont.Bold)
        self.highlighting_rules.append((r'\bclass\s+\w+', class_format))
        
        # Functions
        function_format = QTextCharFormat()
        function_format.setForeground(QColor(220, 220, 170))  # Yellow
        self.highlighting_rules.append((r'\b[A-Za-z0-9_]+(?=\()', function_format))
        
        # Numbers
        number_format = QTextCharFormat()
        number_format.setForeground(QColor(181, 206, 168))  # Light green
        self.highlighting_rules.append((r'\b[0-9]+\.?[0-9]*[fFlL]?\b', number_format))
        
        # Strings
        string_format = QTextCharFormat()
        string_format.setForeground(QColor(214, 157, 133))  # Orange
        self.highlighting_rules.append((r'"[^"\\]*(\\.[^"\\]*)*"', string_format))
        self.highlighting_rules.append((r"'[^'\\]*(\\.[^'\\]*)*'", string_format))
        
        # Single line comments
        single_comment_format = QTextCharFormat()
        single_comment_format.setForeground(QColor(106, 153, 85))  # Green
        self.highlighting_rules.append((r'//[^\n]*', single_comment_format))
        
        # Multi-line comments
        self.multi_line_comment_format = QTextCharFormat()
        self.multi_line_comment_format.setForeground(QColor(106, 153, 85))  # Green
        
        # Preprocessor
        preprocessor_format = QTextCharFormat()
        preprocessor_format.setForeground(QColor(155, 155, 155))  # Gray
        self.highlighting_rules.append((r'#[^\n]*', preprocessor_format))
        
    def highlightBlock(self, text):
        """Apply syntax highlighting to a block of text"""
        # Apply single-line rules
        for pattern, format in self.highlighting_rules:
            expression = re.compile(pattern)
            for match in expression.finditer(text):
                self.setFormat(match.start(), match.end() - match.start(), format)
        
        # Handle multi-line comments
        self.setCurrentBlockState(0)
        
        start_expression = re.compile(r'/\*')
        end_expression = re.compile(r'\*/')
        
        start_index = 0
        if self.previousBlockState() != 1:
            match = start_expression.search(text, start_index)
            if match:
                start_index = match.start()
            else:
                start_index = -1
        
        while start_index >= 0:
            match = end_expression.search(text, start_index)
            if match:
                end_index = match.end()
                comment_length = end_index - start_index
                self.setCurrentBlockState(0)
            else:
                self.setCurrentBlockState(1)
                comment_length = len(text) - start_index
            
            self.setFormat(start_index, comment_length, self.multi_line_comment_format)
            match = start_expression.search(text, start_index + comment_length)
            if match:
                start_index = match.start()
            else:
                start_index = -1


class MDHDialog(QDialog):
    """Dialog for displaying DH parameters and generating code"""
    
    def __init__(self, parent=None, chain_name="", mdh_parameters=None, standard_dh_parameters=None,
                 mdh_frames=None, standard_dh_frames=None, dh_calibrations=None, chain_joint_data=None,
                 language="en"):
        super().__init__(parent)
        self.chain_name = chain_name
        self.current_language = language
        self.parameter_sets = {
            "mdh": mdh_parameters if mdh_parameters else [],
            "standard": standard_dh_parameters if standard_dh_parameters else [],
        }
        self.frame_sets = {
            "mdh": mdh_frames if mdh_frames else [],
            "standard": standard_dh_frames if standard_dh_frames else [],
        }
        self.dh_calibrations = dh_calibrations if dh_calibrations else {}
        self.chain_joint_data = chain_joint_data if chain_joint_data else []
        self.current_convention = "mdh"
        self.output_language = "cpp"
        self._worker_thread = None
        self._worker = None
        self._ui_ready = False
        self.init_ui()
        
    def init_ui(self):
        """Initialize the user interface"""
        self.setWindowTitle(f"DH Parameters - {self.chain_name}")
        self.setMinimumSize(900, 560)
        self.resize(1280, 820)
        self.setSizeGripEnabled(True)
        self.setWindowFlags(
            self.windowFlags()
            | Qt.Window
            | Qt.WindowMinimizeButtonHint
            | Qt.WindowMaximizeButtonHint
        )
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet(
            """
            QSplitter::handle {
                background: #d7e4f2;
                border-radius: 3px;
            }
            QSplitter::handle:horizontal {
                width: 10px;
                margin: 6px 2px;
            }
            QSplitter::handle:vertical {
                height: 10px;
                margin: 2px 6px;
            }
            QComboBox QAbstractItemView {
                background: #ffffff;
                color: #1f2a37;
                selection-background-color: #dcecff;
                selection-color: #16324f;
                border: 1px solid #cfdbe8;
                outline: 0;
            }
            QComboBox QAbstractItemView::item {
                min-height: 26px;
                padding: 4px 8px;
                color: #1f2a37;
            }
            QComboBox QAbstractItemView::item:selected {
                background: #dcecff;
                color: #16324f;
            }
            """
        )
        
        # Main layout
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(8)
        
        # Create left panel for MDH parameters
        left_panel = self.create_left_panel()
        
        # Create right panel for code display
        right_panel = self.create_right_panel()
        
        # Add panels to main layout with splitter
        self.main_splitter = QSplitter(Qt.Horizontal)
        self.main_splitter.setChildrenCollapsible(False)
        self.main_splitter.setHandleWidth(10)
        self.main_splitter.setOpaqueResize(True)
        self.main_splitter.addWidget(left_panel)
        self.main_splitter.addWidget(right_panel)
        self.main_splitter.setSizes([420, 760])
        self.main_splitter.setStretchFactor(0, 0)
        self.main_splitter.setStretchFactor(1, 1)
        
        main_layout.addWidget(self.main_splitter)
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
        
    def create_left_panel(self):
        """Create the left panel with MDH parameters table and buttons"""
        left_widget = QWidget()
        left_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        left_layout = QVBoxLayout(left_widget)
        
        # Add title
        self.title_label = QLabel("DH Parameters")
        self.title_label.setStyleSheet("font-weight: bold; font-size: 14px;")
        left_layout.addWidget(self.title_label)

        convention_layout = QHBoxLayout()
        self.convention_label = QLabel("Convention:")
        convention_layout.addWidget(self.convention_label)
        self.convention_combo = QComboBox()
        self.convention_combo.addItem("Modified DH (MDH)", "mdh")
        self.convention_combo.addItem("Standard DH", "standard")
        self.convention_combo.currentIndexChanged.connect(self.on_convention_changed)
        convention_layout.addWidget(self.convention_combo)
        self.language_label = QLabel("Language:")
        convention_layout.addWidget(self.language_label)
        self.language_combo = QComboBox()
        self.language_combo.addItem("English", "en")
        self.language_combo.addItem("中文", "zh")
        self.language_combo.setCurrentIndex(0 if self.current_language == "en" else 1)
        self.language_combo.currentIndexChanged.connect(self.on_language_changed)
        convention_layout.addWidget(self.language_combo)
        self.output_label = QLabel("Output:")
        convention_layout.addWidget(self.output_label)
        self.output_combo = QComboBox()
        self.output_combo.addItem("C++", "cpp")
        self.output_combo.addItem("Python", "python")
        self.output_combo.currentIndexChanged.connect(self.on_output_changed)
        convention_layout.addWidget(self.output_combo)
        convention_layout.addStretch()
        left_layout.addLayout(convention_layout)
        
        # Create table for MDH parameters
        self.mdh_table = QTableWidget()
        self.mdh_table.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.mdh_table.setMinimumHeight(120)
        self.mdh_table.setColumnCount(5)  # Joint, theta, d, a, alpha
        self.mdh_table.setHorizontalHeaderLabels(["Joint", "θ (rad)", "d", "a", "α (rad)"])
        
        # Set row count
        self.mdh_table.setRowCount(len(self.current_parameters))
        
        # Fill table with MDH parameters
        for i, params in enumerate(self.current_parameters):
            # Joint name
            joint_item = QTableWidgetItem(f"Joint {i+1}")
            self.mdh_table.setItem(i, 0, joint_item)
            
            # MDH parameters: theta, d, a, alpha
            for j, param in enumerate(params):
                param_item = QTableWidgetItem(f"{param:.4f}")
                self.mdh_table.setItem(i, j+1, param_item)
        
        # Resize columns to content
        self.mdh_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        
        left_layout.addWidget(self.mdh_table)
        
        # Create buttons
        buttons_layout = QHBoxLayout()
        
        self.btn_forward_kinematics = QPushButton("Forward Kinematics")
        self.btn_forward_kinematics.clicked.connect(self.on_forward_kinematics)
        
        self.btn_jacobian = QPushButton("Jacobian")
        self.btn_jacobian.clicked.connect(self.on_jacobian)

        self.btn_inverse_kinematics = QPushButton("Inverse Kinematics")
        self.btn_inverse_kinematics.clicked.connect(self.on_inverse_kinematics)

        self.btn_coordinate_frames = QPushButton("Coordinate Frames")
        self.btn_coordinate_frames.clicked.connect(self.on_coordinate_frames)
        
        self.btn_dynamic_base_regressor = QPushButton("Dynamic Base Regressor")
        self.btn_dynamic_base_regressor.clicked.connect(self.on_dynamic_base_regressor)
        
        self.btn_save_mdh = QPushButton("Save DH")
        self.btn_save_mdh.clicked.connect(self.on_save_mdh)
        
        buttons_layout.addWidget(self.btn_forward_kinematics)
        buttons_layout.addWidget(self.btn_jacobian)
        buttons_layout.addWidget(self.btn_inverse_kinematics)
        buttons_layout.addWidget(self.btn_coordinate_frames)
        buttons_layout.addWidget(self.btn_dynamic_base_regressor)
        buttons_layout.addWidget(self.btn_save_mdh)
        
        left_layout.addLayout(buttons_layout)
        
        return left_widget

    @property
    def current_parameters(self):
        return self.parameter_sets[self.current_convention]

    def current_convention_label(self):
        return "MDH" if self.current_convention == "mdh" else "Standard DH"

    def on_convention_changed(self, *_args):
        if not self._ui_ready:
            return
        convention_combo = self._qt_alive("convention_combo")
        if convention_combo is None:
            return
        self.current_convention = convention_combo.currentData()
        self.update_mdh_parameters(self.current_parameters)
        header_text_edit = self._qt_alive("header_text_edit")
        if header_text_edit is not None:
            header_text_edit.clear()
        cpp_text_edit = self._qt_alive("cpp_text_edit")
        if cpp_text_edit is not None:
            cpp_text_edit.clear()

    def on_language_changed(self, *_args):
        if not self._ui_ready:
            return
        language_combo = self._qt_alive("language_combo")
        if language_combo is None:
            return
        self.current_language = language_combo.currentData()
        self.retranslate_ui()

    def on_output_changed(self, *_args):
        if not self._ui_ready:
            return
        output_combo = self._qt_alive("output_combo")
        if output_combo is None:
            return
        self.output_language = output_combo.currentData()
        self.header_text_edit.clear()
        self.cpp_text_edit.clear()
        self.retranslate_ui()
    
    def create_right_panel(self):
        """Create the right panel with header and cpp file display areas"""
        right_widget = QWidget()
        right_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        right_layout = QVBoxLayout(right_widget)
        
        # Create splitter for top and bottom sections
        self.vertical_splitter = QSplitter(Qt.Vertical)
        self.vertical_splitter.setChildrenCollapsible(False)
        self.vertical_splitter.setHandleWidth(10)
        self.vertical_splitter.setOpaqueResize(True)
        
        # Top section for .h header file
        self.header_group = QGroupBox("Header File or Python Usage")
        self.header_group.setMinimumHeight(80)
        self.header_group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        header_layout = QVBoxLayout(self.header_group)
        
        # Add copy button for header
        header_button_layout = QHBoxLayout()
        self.btn_copy_header = QPushButton("Copy")
        self.btn_copy_header.clicked.connect(self.on_copy_header)
        header_button_layout.addWidget(self.btn_copy_header)
        header_button_layout.addStretch()
        header_layout.addLayout(header_button_layout)
        
        self.header_text_edit = QTextEdit()
        self.header_text_edit.setReadOnly(True)
        self.header_text_edit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.header_text_edit.setMinimumHeight(60)
        self.header_text_edit.setPlaceholderText("Header file or Python usage content will be displayed here...")
        # Set monospace font for code
        font = QFont("Consolas", 10)
        font.setStyleHint(QFont.Monospace)
        self.header_text_edit.setFont(font)
        # Add syntax highlighter
        self.header_highlighter = CppSyntaxHighlighter(self.header_text_edit.document())
        header_layout.addWidget(self.header_text_edit)
        
        # Bottom section for .cpp file
        self.cpp_group = QGroupBox(".cpp Source File")
        self.cpp_group.setMinimumHeight(80)
        self.cpp_group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        cpp_layout = QVBoxLayout(self.cpp_group)
        
        # Add copy button for cpp
        cpp_button_layout = QHBoxLayout()
        self.btn_copy_cpp = QPushButton("Copy")
        self.btn_copy_cpp.clicked.connect(self.on_copy_cpp)
        cpp_button_layout.addWidget(self.btn_copy_cpp)
        cpp_button_layout.addStretch()
        cpp_layout.addLayout(cpp_button_layout)
        
        self.cpp_text_edit = QTextEdit()
        self.cpp_text_edit.setReadOnly(True)
        self.cpp_text_edit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.cpp_text_edit.setMinimumHeight(60)
        self.cpp_text_edit.setPlaceholderText("Source file content will be displayed here...")
        # Set monospace font for code
        font = QFont("Consolas", 10)
        font.setStyleHint(QFont.Monospace)
        self.cpp_text_edit.setFont(font)
        # Add syntax highlighter
        self.cpp_highlighter = CppSyntaxHighlighter(self.cpp_text_edit.document())
        cpp_layout.addWidget(self.cpp_text_edit)
        
        # Add both sections to vertical splitter
        self.vertical_splitter.addWidget(self.header_group)
        self.vertical_splitter.addWidget(self.cpp_group)
        self.vertical_splitter.setSizes([340, 340])
        self.vertical_splitter.setStretchFactor(0, 1)
        self.vertical_splitter.setStretchFactor(1, 1)
        
        self.status_row = QWidget()
        status_layout = QHBoxLayout(self.status_row)
        status_layout.setContentsMargins(0, 0, 0, 0)
        status_layout.setSpacing(8)
        self.status_label = QLabel("")
        self.status_label.setStyleSheet("color: #60758d;")
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 0)
        self.progress_bar.setVisible(False)
        self.progress_bar.setTextVisible(False)
        self.progress_bar.setFixedHeight(8)
        status_layout.addWidget(self.status_label, 1)
        status_layout.addWidget(self.progress_bar, 1)

        right_layout.addWidget(self.status_row)
        right_layout.addWidget(self.vertical_splitter)
        
        return right_widget

    def retranslate_ui(self):
        if sip.isdeleted(self):
            return
        self.setWindowTitle(
            self.tr_text(f"DH Parameters - {self.chain_name}", f"DH 参数 - {self.chain_name}")
        )
        title_label = self._qt_alive("title_label")
        if title_label is not None:
            title_label.setText(self.tr_text("DH Parameters", "DH 参数"))
        convention_label = self._qt_alive("convention_label")
        if convention_label is not None:
            convention_label.setText(self.tr_text("Convention:", "约定："))
        language_label = self._qt_alive("language_label")
        if language_label is not None:
            language_label.setText(self.tr_text("Language:", "语言："))
        output_label = self._qt_alive("output_label")
        if output_label is not None:
            output_label.setText(self.tr_text("Output:", "输出："))
        convention_combo = self._qt_alive("convention_combo")
        if convention_combo is not None:
            convention_combo.setItemText(0, self.tr_text("Modified DH (MDH)", "修正型 DH (MDH)"))
            convention_combo.setItemText(1, self.tr_text("Standard DH", "标准 DH"))
        output_combo = self._qt_alive("output_combo")
        if output_combo is not None:
            output_combo.setItemText(0, "C++")
            output_combo.setItemText(1, "Python")
        mdh_table = self._qt_alive("mdh_table")
        if mdh_table is not None:
            mdh_table.setHorizontalHeaderLabels([
            self.tr_text("Joint", "关节"),
            "θ (rad)",
            "d",
            "a",
            "α (rad)",
            ])
        btn_forward_kinematics = self._qt_alive("btn_forward_kinematics")
        if btn_forward_kinematics is not None:
            btn_forward_kinematics.setText(self.tr_text("Forward Kinematics", "正运动学"))
        btn_jacobian = self._qt_alive("btn_jacobian")
        if btn_jacobian is not None:
            btn_jacobian.setText(self.tr_text("Jacobian", "雅可比矩阵"))
        btn_inverse_kinematics = self._qt_alive("btn_inverse_kinematics")
        if btn_inverse_kinematics is not None:
            btn_inverse_kinematics.setText(self.tr_text("Inverse Kinematics", "逆运动学"))
        btn_coordinate_frames = self._qt_alive("btn_coordinate_frames")
        if btn_coordinate_frames is not None:
            btn_coordinate_frames.setText(self.tr_text("Coordinate Frames", "坐标系"))
        btn_dynamic_base_regressor = self._qt_alive("btn_dynamic_base_regressor")
        if btn_dynamic_base_regressor is not None:
            btn_dynamic_base_regressor.setText(self.tr_text("Dynamic Base Regressor", "动力学基回归"))
        btn_save_mdh = self._qt_alive("btn_save_mdh")
        if btn_save_mdh is not None:
            btn_save_mdh.setText(self.tr_text("Save DH", "保存 DH"))
        header_group = self._qt_alive("header_group")
        if header_group is not None:
            header_group.setTitle(
                self.tr_text("C++ Header / Python Usage", "C++ 头文件 / Python 用法")
                if self.output_language == "cpp"
                else self.tr_text("Python Usage", "Python 用法")
            )
        cpp_group = self._qt_alive("cpp_group")
        if cpp_group is not None:
            cpp_group.setTitle(
                self.tr_text("C++ Source File", "C++ 源文件")
                if self.output_language == "cpp"
                else self.tr_text("Python Script", "Python 脚本")
            )
        status_label = self._qt_alive("status_label")
        if status_label is not None:
            status_label.setText("")
        btn_copy_header = self._qt_alive("btn_copy_header")
        if btn_copy_header is not None:
            btn_copy_header.setText(self.tr_text("Copy", "复制"))
        btn_copy_cpp = self._qt_alive("btn_copy_cpp")
        if btn_copy_cpp is not None:
            btn_copy_cpp.setText(self.tr_text("Copy", "复制"))
        header_text_edit = self._qt_alive("header_text_edit")
        if header_text_edit is not None:
            header_text_edit.setPlaceholderText(
            self.tr_text(
                "Header file or Python usage content will be displayed here...",
                "这里会显示头文件内容或 Python 用法...",
            )
        )
        cpp_text_edit = self._qt_alive("cpp_text_edit")
        if cpp_text_edit is not None:
            cpp_text_edit.setPlaceholderText(
            self.tr_text(
                "Source file content will be displayed here...",
                "这里会显示源文件内容...",
            )
        )
    
    def on_forward_kinematics(self):
        """Handle Forward Kinematics button click"""
        if not self.current_parameters:
            QMessageBox.warning(
                self,
                self.tr_text("No Parameters", "没有参数"),
                self.tr_text(
                    "No DH parameters are available for the selected convention.",
                    "当前选定约定下没有可用的 DH 参数。",
                ),
            )
            return
        calibration = self.current_calibration()
        if calibration.get("consistent"):
            if self.output_language == "python":
                usage, code = forward_kinematics.generate_python_fk(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                )
                self.set_output_text(usage, code)
                return
            self.start_codegen_task(
                forward_kinematics.FK_SYM(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                ).gencpp,
                self.on_two_panel_codegen_ready,
                "Generating calibrated forward kinematics..."
            )
            return

        usage, code = urdf_numeric_kinematics.generate_python_kinematics(
            self.chain_joint_data,
            title=f"{self.current_convention_label()} fallback to URDF-calibrated FK",
        )
        usage += (
            f"\nSelected {self.current_convention_label()} model is not numerically consistent "
            f"(max error {calibration.get('max_error', float('inf')):.6f}), so the generated tool uses URDF truth.\n"
        )
        self.set_output_text(usage, code)
    
    def on_jacobian(self):
        """Handle Jacobian button click"""
        if not self.current_parameters:
            QMessageBox.warning(
                self,
                self.tr_text("No Parameters", "没有参数"),
                self.tr_text(
                    "No DH parameters are available for the selected convention.",
                    "当前选定约定下没有可用的 DH 参数。",
                ),
            )
            return
        calibration = self.current_calibration()
        if calibration.get("consistent"):
            if self.output_language == "python":
                usage, code = jacobian.generate_python_jacobian(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                )
                self.set_output_text(usage, code)
                return
            self.start_codegen_task(
                jacobian.JAC_SYM(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                ).gencpp,
                self.on_two_panel_codegen_ready,
                "Generating calibrated Jacobian..."
            )
            return

        usage, code = urdf_numeric_kinematics.generate_python_kinematics(
            self.chain_joint_data,
            title=f"{self.current_convention_label()} fallback to URDF-calibrated Jacobian",
        )
        usage += (
            f"\nSelected {self.current_convention_label()} model is not numerically consistent "
            f"(max error {calibration.get('max_error', float('inf')):.6f}), so the generated tool uses URDF truth.\n"
        )
        self.set_output_text(usage, code)

    def on_inverse_kinematics(self):
        """Generate a numerical IK Python example."""
        if not self.current_parameters:
            QMessageBox.warning(
                self,
                self.tr_text("No Parameters", "没有参数"),
                self.tr_text(
                    "No DH parameters are available for the selected convention.",
                    "当前选定约定下没有可用的 DH 参数。",
                ),
            )
            return
        calibration = self.current_calibration()
        if calibration.get("consistent"):
            if self.output_language == "python":
                ik_usage, ik_code = inverse_kinematics.generate_python_ik(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                )
            else:
                ik_code, ik_usage = inverse_kinematics.generate_cpp_ik(
                    self.current_parameters,
                    convention=self.current_convention,
                    tool_transform=calibration.get("tool_transform"),
                )
        else:
            ik_usage, ik_code = urdf_numeric_kinematics.generate_python_kinematics(
                self.chain_joint_data,
                title=f"{self.current_convention_label()} fallback to URDF-calibrated IK",
            )
            ik_usage += (
                f"\nSelected {self.current_convention_label()} model is not numerically consistent "
                f"(max error {calibration.get('max_error', float('inf')):.6f}), so the generated tool uses URDF truth.\n"
            )
        self.header_text_edit.setPlainText(ik_usage)
        self.cpp_text_edit.setPlainText(ik_code)

    def on_coordinate_frames(self):
        frames = self.frame_sets.get(self.current_convention, [])
        if not frames:
            QMessageBox.warning(
                self,
                self.tr_text("No Frames", "没有坐标系"),
                self.tr_text(
                    "No coordinate frames are available for the selected convention.",
                    "当前选定约定下没有可用的坐标系。",
                ),
            )
            return

        lines = [f"{self.current_convention_label()} Coordinate Frames - {self.chain_name}", "=" * 60, ""]
        for frame in frames:
            lines.append(frame["name"])
            lines.append(f"  origin = [{frame['origin'][0]: .6f}, {frame['origin'][1]: .6f}, {frame['origin'][2]: .6f}]")
            lines.append(f"  x_axis = [{frame['x_axis'][0]: .6f}, {frame['x_axis'][1]: .6f}, {frame['x_axis'][2]: .6f}]")
            lines.append(f"  y_axis = [{frame['y_axis'][0]: .6f}, {frame['y_axis'][1]: .6f}, {frame['y_axis'][2]: .6f}]")
            lines.append(f"  z_axis = [{frame['z_axis'][0]: .6f}, {frame['z_axis'][1]: .6f}, {frame['z_axis'][2]: .6f}]")
            lines.append("")

        self.header_text_edit.setPlainText("\n".join(lines))
        self.cpp_text_edit.clear()
        
    def on_dynamic_base_regressor(self):
        """Handle Dynamic Base Regressor button click"""
        if not self.current_parameters:
            QMessageBox.warning(
                self,
                self.tr_text("No Parameters", "没有参数"),
                self.tr_text(
                    "No DH parameters are available for the selected convention.",
                    "当前选定约定下没有可用的 DH 参数。",
                ),
            )
            return
        calibration = self.current_calibration()
        if not calibration.get("consistent"):
            QMessageBox.warning(
                self,
                self.tr_text("Inconsistent DH Model", "DH 模型不一致"),
                self.tr_text(
                    (
                        f"{self.current_convention_label()} for this chain is not numerically consistent "
                        f"(max error {calibration.get('max_error', float('inf')):.6f}). "
                        "Dynamic Base Regressor is therefore disabled for this convention. "
                        "Please use MDH or the URDF-calibrated kinematics tools."
                    ),
                    (
                        f"该链的 {self.current_convention_label()} 数值不一致 "
                        f"(最大误差 {calibration.get('max_error', float('inf')):.6f})。"
                        "因此当前约定下已禁用动力学基回归。"
                        "请改用 MDH 或基于 URDF 校准的运动学工具。"
                    ),
                ),
            )
            return

        if self._worker_thread is not None:
            QMessageBox.information(
                self,
                self.tr_text("Busy", "忙碌中"),
                self.tr_text(
                    "Dynamic base regressor generation is already running.",
                    "动力学基回归正在生成中。",
                ),
            )
            return

        self.header_text_edit.setPlainText("Generating dynamic base regressor... This may take a while.")
        self.cpp_text_edit.clear()
        self.set_worker_enabled(False)

        if self.output_language == "python":
            self.start_codegen_task(
                dynamic_base_regressor.create_python_wrapper,
                self.on_dynamic_base_regressor_python_ready,
                "Generating dynamic base regressor Python wrapper... This may take a while.",
                self.current_parameters,
                dh_convention=self.current_convention,
            )
            return

        self.start_codegen_task(
            dynamic_base_regressor.create_gx7,
            self.on_dynamic_base_regressor_ready,
            "Generating dynamic base regressor... This may take a while.",
            self.current_parameters,
            dh_convention=self.current_convention,
        )

    def current_calibration(self):
        return self.dh_calibrations.get(self.current_convention, {})

    def on_dynamic_base_regressor_ready(self, result):
        code, usage = result
        self.set_output_text(usage, code)

    def on_dynamic_base_regressor_python_ready(self, result):
        usage, code, _ = result
        self.set_output_text(usage, code)

    def on_two_panel_codegen_ready(self, result):
        code, header = result
        self.set_output_text(header, code)

    def on_codegen_failed(self, error_text):
        self.header_text_edit.clear()
        self.cpp_text_edit.clear()
        self.set_progress_state(False, "")
        QMessageBox.critical(
            self,
            self.tr_text("Code Generation Error", "代码生成错误"),
            error_text,
        )

    def on_worker_finished(self):
        if self._worker is not None:
            self._worker.deleteLater()
            self._worker = None
        if self._worker_thread is not None:
            self._worker_thread.deleteLater()
            self._worker_thread = None
        self.set_worker_enabled(True)
        self.set_progress_state(False, "")

    def set_worker_enabled(self, enabled):
        for button in (
            self.btn_forward_kinematics,
            self.btn_jacobian,
            self.btn_inverse_kinematics,
            self.btn_coordinate_frames,
            self.btn_dynamic_base_regressor,
            self.btn_save_mdh,
        ):
            button.setEnabled(enabled)
        self.convention_combo.setEnabled(enabled)
        self.output_combo.setEnabled(enabled)

    def start_codegen_task(self, func, ready_handler, status_text, *args, **kwargs):
        if self._worker_thread is not None:
            QMessageBox.information(
                self,
                self.tr_text("Busy", "忙碌中"),
                self.tr_text("Code generation is already running.", "代码生成正在进行中。"),
            )
            return

        self.header_text_edit.setPlainText(status_text)
        self.cpp_text_edit.clear()
        self.set_worker_enabled(False)
        self.set_progress_state(True, status_text)

        self._worker_thread = QThread(self)
        self._worker = CodegenWorker(func, *args, **kwargs)
        self._worker.moveToThread(self._worker_thread)
        self._worker_thread.started.connect(self._worker.run)
        self._worker.finished.connect(ready_handler)
        self._worker.failed.connect(self.on_codegen_failed)
        self._worker.finished.connect(self._worker_thread.quit)
        self._worker.failed.connect(self._worker_thread.quit)
        self._worker_thread.finished.connect(self.on_worker_finished)
        self._worker_thread.start()

    def set_output_text(self, header_text, source_text):
        large_output = max(len(header_text), len(source_text)) > 200000
        self.set_highlighting_enabled(not large_output)

        if large_output:
            header_text = (
                "Large code output detected. Syntax highlighting was disabled to keep the UI responsive.\n\n"
                + header_text
            )
            self.status_label.setText(
                self.tr_text(
                    "Large output generated. Use the scrollbars to inspect the full content.",
                    "已生成大体积输出，请使用滚动条查看完整内容。",
                )
            )
        elif not self.progress_bar.isVisible():
            self.status_label.setText("")

        self.header_text_edit.setPlainText(header_text)
        self.cpp_text_edit.setPlainText(source_text)

    def set_highlighting_enabled(self, enabled):
        if enabled:
            self.header_highlighter.setDocument(self.header_text_edit.document())
            self.cpp_highlighter.setDocument(self.cpp_text_edit.document())
        else:
            self.header_highlighter.setDocument(None)
            self.cpp_highlighter.setDocument(None)

    def set_progress_state(self, active, message):
        self.progress_bar.setVisible(active)
        if active:
            self.status_label.setText(message)

    
    def update_mdh_parameters(self, mdh_parameters):
        """Update the MDH parameters in the table"""
        # Update table row count
        self.mdh_table.setRowCount(len(mdh_parameters))
        
        # Fill table with new MDH parameters
        for i, params in enumerate(mdh_parameters):
            # Joint name
            joint_item = QTableWidgetItem(f"Joint {i+1}")
            self.mdh_table.setItem(i, 0, joint_item)
            
            # MDH parameters: theta, d, a, alpha
            for j, param in enumerate(params):
                param_item = QTableWidgetItem(f"{param:.4f}")
                self.mdh_table.setItem(i, j+1, param_item)
    
    def on_save_mdh(self):
        """Save MDH parameters to a text file"""
        file_path, _ = QFileDialog.getSaveFileName(
            self,
            self.tr_text("Save DH Parameters", "保存 DH 参数"),
            f"{self.chain_name}_{self.current_convention}_parameters.txt",
            "Text Files (*.txt)"
        )
        
        if file_path:
            try:
                with open(file_path, 'w') as f:
                    # Write header
                    f.write(f"{self.current_convention_label()} Parameters for {self.chain_name}\n")
                    f.write("=" * 50 + "\n\n")
                    
                    # Write column headers
                    f.write(f"{'Joint':<10} {'theta (rad)':<12} {'d':<12} {'a':<12} {'α (rad)':<12}\n")
                    f.write("-" * 60 + "\n")
                    
                    # Write DH parameters
                    for i, params in enumerate(self.current_parameters):
                        joint_name = f"Joint {i+1}"
                        theta, d, a, alpha = params
                        f.write(f"{joint_name:<10} {theta:<4.8f} {d:<4.8f} {a:<4.8f} {alpha:<4.8f}\n")
                    
                    f.write("\n" + "=" * 50 + "\n")
                    f.write(f"Total joints: {len(self.current_parameters)}\n")
                
                QMessageBox.information(
                    self,
                    self.tr_text("Success", "成功"),
                    self.tr_text(
                        f"{self.current_convention_label()} parameters saved to:\n{file_path}",
                        f"{self.current_convention_label()} 参数已保存到：\n{file_path}",
                    ),
                )
            except Exception as e:
                QMessageBox.critical(
                    self,
                    self.tr_text("Error", "错误"),
                    self.tr_text(
                        f"Failed to save DH parameters:\n{str(e)}",
                        f"保存 DH 参数失败：\n{str(e)}",
                    ),
                )
    
    def on_copy_header(self):
        """Copy header code to clipboard"""
        clipboard = QApplication.clipboard()
        clipboard.setText(self.header_text_edit.toPlainText())
        QMessageBox.information(
            self,
            self.tr_text("Copied", "已复制"),
            self.tr_text("Header code copied to clipboard!", "头文件代码已复制到剪贴板！"),
        )
    
    def on_copy_cpp(self):
        """Copy source code to clipboard"""
        clipboard = QApplication.clipboard()
        clipboard.setText(self.cpp_text_edit.toPlainText())
        QMessageBox.information(
            self,
            self.tr_text("Copied", "已复制"),
            self.tr_text("Source code copied to clipboard!", "源代码已复制到剪贴板！"),
        )


class CodegenWorker(QObject):
    finished = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, func, *args, **kwargs):
        super().__init__()
        self.func = func
        self.args = args
        self.kwargs = kwargs

    def run(self):
        try:
            result = self.func(*self.args, **self.kwargs)
        except Exception as exc:
            self.failed.emit(f"{type(exc).__name__}: {exc}")
            return
        self.finished.emit(result)
