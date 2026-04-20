#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
DH 与 URDF 一致性验证窗口。

主要用于录入 DH 参数、执行对照分析，并把结果展示给用户。
"""

import os

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QComboBox,
    QDialog,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QPlainTextEdit,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QHeaderView,
    QSplitter,
)

from dh_conversion_utils import (
    DEFAULT_LIMITS,
    extract_dh_from_urdf,
    normalize_joint_rows,
)
from strict_dh_urdf_verifier import analyze_strict_dh_urdf_consistency


class DHConversionDialog(QDialog):
    """DH 参数录入、校验与日志展示窗口。"""
    HEADERS = [
        "joint_name",
        "theta_offset",
        "d",
        "a",
        "alpha",
        "lower",
        "upper",
        "effort_min",
        "effort_max",
        "vel_min",
        "vel_max",
    ]
    CORRESPONDENCE_HEADERS = [
        "physical_name",
        "dh_index",
        "urdf_joint_name",
        "urdf_index",
        "dh_axis_definition",
        "urdf_axis",
        "direction_consistent",
        "sign_flip",
        "zero_offset",
        "note",
    ]

    def __init__(self, parent=None, current_urdf_file=None, language="en"):
        super().__init__(parent)
        self.parent_viewer = parent
        self.current_urdf_file = current_urdf_file
        self.current_language = language
        self.latest_strict_result = None
        self.setWindowTitle("DH / Pinocchio Validator")
        self.resize(1360, 900)
        self.init_ui()
        self.populate_default_rows()
        if current_urdf_file:
            self.urdf_path_edit.setText(current_urdf_file)
            self.refresh_urdf_options()
            self.replace_log(
                self.tr_text(
                    "URDF loaded. Fill in the DH table manually, then run Pinocchio consistency validation.",
                    "已加载 URDF。请手动填写 DH 参数表，然后运行 Pinocchio 一致性验证。",
                )
            )

    def tr_text(self, en, zh):
        return zh if self.current_language == "zh" else en

    def init_ui(self):
        layout = QVBoxLayout(self)

        self.convention_combo = QComboBox()
        self.convention_combo.addItem("Standard DH", "standard")
        self.convention_combo.addItem("Modified DH", "modified")
        self.urdf_path_edit = QLineEdit()
        self.base_link_combo = QComboBox()
        self.end_frame_combo = QComboBox()
        self.base_link_combo.setEditable(True)
        self.end_frame_combo.setEditable(True)

        setup_group = QGroupBox(self.tr_text("URDF / DH Validation Setup", "URDF / DH 验证设置"))
        setup_layout = QGridLayout()
        browse_urdf_btn = QPushButton(self.tr_text("Browse URDF", "选择 URDF"))
        browse_urdf_btn.clicked.connect(self.choose_urdf_file)
        current_btn = QPushButton(self.tr_text("Use Current", "使用当前"))
        current_btn.clicked.connect(self.use_current_urdf)

        setup_layout.addWidget(QLabel(self.tr_text("URDF File", "URDF 文件")), 0, 0)
        setup_layout.addWidget(self.urdf_path_edit, 0, 1, 1, 2)
        setup_layout.addWidget(current_btn, 0, 3)
        setup_layout.addWidget(browse_urdf_btn, 0, 4)
        setup_layout.addWidget(QLabel(self.tr_text("Convention", "参数约定")), 1, 0)
        setup_layout.addWidget(self.convention_combo, 1, 1)
        setup_layout.addWidget(QLabel(self.tr_text("Base Link", "基坐标 link")), 1, 2)
        setup_layout.addWidget(self.base_link_combo, 1, 3)
        setup_layout.addWidget(QLabel(self.tr_text("End Frame/Link", "末端 frame/link")), 1, 4)
        setup_layout.addWidget(self.end_frame_combo, 1, 5)
        setup_group.setLayout(setup_layout)
        layout.addWidget(setup_group)

        guidance_group = QGroupBox(self.tr_text("Workflow", "使用流程"))
        convention_layout = QHBoxLayout()
        convention_layout.addWidget(
            QLabel(
                self.tr_text(
                    "URDF is the source of truth. Enter DH manually and compare against URDF/Pinocchio.",
                    "以 URDF 为真值。手动输入 DH 参数，并与 URDF/Pinocchio 做一致性对比。",
                )
            )
        )
        convention_layout.addStretch()
        guidance_group.setLayout(convention_layout)
        layout.addWidget(guidance_group)

        table_group = QGroupBox(self.tr_text("DH Table", "DH 参数表"))
        table_layout = QVBoxLayout()
        self.table = QTableWidget(0, len(self.HEADERS))
        self.table.setHorizontalHeaderLabels(self.HEADERS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        table_layout.addWidget(self.table)

        table_buttons = QHBoxLayout()
        add_row_btn = QPushButton(self.tr_text("Add Row", "新增行"))
        add_row_btn.clicked.connect(self.add_row)
        remove_row_btn = QPushButton(self.tr_text("Remove Row", "删除行"))
        remove_row_btn.clicked.connect(self.remove_selected_rows)
        self.extract_btn = QPushButton(self.tr_text("Auto-Fill Suggested DH", "自动预填建议 DH"))
        self.extract_btn.clicked.connect(self.extract_from_urdf)
        self.validate_btn = QPushButton(self.tr_text("Run Pinocchio Validation", "运行 Pinocchio 验证"))
        self.validate_btn.clicked.connect(self.run_strict_consistency_check)
        table_buttons.addWidget(add_row_btn)
        table_buttons.addWidget(remove_row_btn)
        table_buttons.addStretch()
        table_buttons.addWidget(self.extract_btn)
        table_buttons.addWidget(self.validate_btn)
        table_layout.addLayout(table_buttons)
        table_group.setLayout(table_layout)
        layout.addWidget(table_group, 1)

        for col in range(5, len(self.HEADERS)):
            self.table.setColumnHidden(col, True)

        bottom_splitter = QSplitter(Qt.Horizontal)

        correspondence_group = QGroupBox(self.tr_text("Joint Correspondence", "关节对应关系"))
        correspondence_layout = QVBoxLayout()
        self.correspondence_table = QTableWidget(0, len(self.CORRESPONDENCE_HEADERS))
        self.correspondence_table.setHorizontalHeaderLabels(self.CORRESPONDENCE_HEADERS)
        self.correspondence_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.correspondence_table.verticalHeader().setVisible(False)
        correspondence_layout.addWidget(self.correspondence_table)
        correspondence_group.setLayout(correspondence_layout)

        report_group = QGroupBox(self.tr_text("Validation Report", "验证报告"))
        report_layout = QVBoxLayout()
        self.log_output = QPlainTextEdit()
        self.log_output.setReadOnly(True)
        report_layout.addWidget(self.log_output)
        export_layout = QHBoxLayout()
        export_report_btn = QPushButton(self.tr_text("Export Report", "导出报告"))
        export_report_btn.clicked.connect(self.export_report)
        export_script_btn = QPushButton(self.tr_text("Export Python Template", "导出 Python 模板"))
        export_script_btn.clicked.connect(self.export_python_template)
        export_layout.addWidget(export_report_btn)
        export_layout.addWidget(export_script_btn)
        report_layout.addLayout(export_layout)
        report_group.setLayout(report_layout)

        bottom_splitter.addWidget(correspondence_group)
        bottom_splitter.addWidget(report_group)
        bottom_splitter.setSizes([620, 720])
        layout.addWidget(bottom_splitter, 1)

    def populate_default_rows(self):
        defaults = []
        for i in range(6):
            row = {"joint_name": f"joint{i + 1}", "theta_offset": 0.0, "d": 0.0, "a": 0.0, "alpha": 0.0}
            row.update(DEFAULT_LIMITS)
            defaults.append(row)
        self.set_table_rows(defaults)

    def add_row(self, row_data=None):
        row_index = self.table.rowCount()
        self.table.insertRow(row_index)
        row_data = row_data or {}
        row_data.setdefault("joint_name", f"joint{row_index + 1}")
        for col, header in enumerate(self.HEADERS):
            value = row_data.get(header, DEFAULT_LIMITS.get(header, 0.0 if header != "joint_name" else f"joint{row_index + 1}"))
            item = QTableWidgetItem(str(value))
            if header == "joint_name":
                item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            else:
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.table.setItem(row_index, col, item)

    def set_table_rows(self, rows):
        self.table.setRowCount(0)
        for row in rows:
            self.add_row(row)

    def remove_selected_rows(self):
        selected = sorted({index.row() for index in self.table.selectedIndexes()}, reverse=True)
        for row in selected:
            self.table.removeRow(row)
        if self.table.rowCount() == 0:
            self.add_row()

    def choose_urdf_file(self):
        filename, _ = QFileDialog.getOpenFileName(
            self,
            self.tr_text("Select URDF", "选择 URDF"),
            self.urdf_path_edit.text() or "",
            "URDF Files (*.urdf)",
        )
        if filename:
            self.urdf_path_edit.setText(filename)
            self.refresh_urdf_options()

    def use_current_urdf(self):
        if self.parent_viewer and getattr(self.parent_viewer, "current_urdf_file", None):
            self.current_urdf_file = self.parent_viewer.current_urdf_file
            self.urdf_path_edit.setText(self.current_urdf_file)
            self.refresh_urdf_options()

    def current_convention(self):
        return self.convention_combo.currentData()

    def current_joint_rows(self):
        rows = []
        for row_index in range(self.table.rowCount()):
            row = {}
            for col, header in enumerate(self.HEADERS):
                item = self.table.item(row_index, col)
                row[header] = item.text().strip() if item is not None else ""
            rows.append(row)
        return normalize_joint_rows(rows)

    def append_log(self, message):
        self.log_output.appendPlainText(message)

    def replace_log(self, message):
        self.log_output.setPlainText(message)

    def refresh_urdf_options(self):
        urdf_file = self.urdf_path_edit.text().strip()
        self.base_link_combo.clear()
        self.end_frame_combo.clear()
        if not urdf_file or not os.path.exists(urdf_file):
            return
        try:
            from urdf_parser import URDFParser

            parser = URDFParser(urdf_file)
            chains, _ = parser.get_chain_info()
            roots = [node.name for node in getattr(parser, "roots", [])]
            ends = []
            for chain in chains:
                if chain["leaf"] not in ends:
                    ends.append(chain["leaf"])
            self.base_link_combo.addItems(roots)
            self.end_frame_combo.addItems(ends)
            if roots:
                self.base_link_combo.setCurrentText(roots[0])
            if ends:
                preferred = max(chains, key=lambda c: len([jt for jt in c["joint_types"] if jt == "revolute"]))
                self.end_frame_combo.setCurrentText(preferred["leaf"])
        except Exception as exc:
            self.append_log(self.tr_text(f"Failed to inspect URDF options: {exc}", f"读取 URDF 候选项失败：{exc}"))

    def set_correspondence_rows(self, rows):
        self.correspondence_table.setRowCount(0)
        for row in rows:
            row_index = self.correspondence_table.rowCount()
            self.correspondence_table.insertRow(row_index)
            for col, header in enumerate(self.CORRESPONDENCE_HEADERS):
                value = row.get(header, "")
                if isinstance(value, bool):
                    text = "yes" if value else "no"
                elif isinstance(value, float):
                    text = f"{value:.6f}"
                else:
                    text = str(value)
                item = QTableWidgetItem(text)
                if header != "urdf_joint_name":
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                self.correspondence_table.setItem(row_index, col, item)

    def correspondence_mapping_overrides(self):
        overrides = {}
        for row_index in range(self.correspondence_table.rowCount()):
            physical_item = self.correspondence_table.item(row_index, 0)
            urdf_item = self.correspondence_table.item(row_index, 2)
            if physical_item is None or urdf_item is None:
                continue
            overrides[physical_item.text().strip()] = urdf_item.text().strip()
        return overrides

    def extract_from_urdf(self):
        urdf_file = self.urdf_path_edit.text().strip()
        if not urdf_file or not os.path.exists(urdf_file):
            QMessageBox.warning(self, "Warning", self.tr_text("Choose a valid URDF file first.", "请先选择有效的 URDF 文件。"))
            return
        try:
            result = extract_dh_from_urdf(urdf_file, convention=self.current_convention())
        except Exception as exc:
            QMessageBox.critical(self, "Error", str(exc))
            return
        self.set_table_rows(result["joint_rows"])
        self.replace_log(
            self.tr_text(
                f"Suggested DH filled from URDF\nLoaded {len(result['joint_rows'])} joints from {urdf_file} using {self.current_convention()} convention.\nYou can now edit the DH table manually and run Pinocchio validation.",
                f"已根据 URDF 预填建议 DH\n已按 {self.current_convention()} 约定从 {urdf_file} 提取 {len(result['joint_rows'])} 个关节参数。\n你现在可以手动调整 DH 参数表，然后运行 Pinocchio 验证。",
            )
        )

    def run_strict_consistency_check(self):
        urdf_file = self.urdf_path_edit.text().strip()
        if not urdf_file or not os.path.exists(urdf_file):
            QMessageBox.warning(self, "Warning", self.tr_text("Choose a valid URDF file first.", "请先选择有效的 URDF 文件。"))
            return
        try:
            self.latest_strict_result = analyze_strict_dh_urdf_consistency(
                dh_convention=self.current_convention(),
                dh_rows=self.current_joint_rows(),
                urdf_file=urdf_file,
                base_link_name=self.base_link_combo.currentText().strip() or None,
                end_frame_name=self.end_frame_combo.currentText().strip() or None,
                joint_name_mapping=self.correspondence_mapping_overrides() if self.correspondence_table.rowCount() else None,
            )
        except Exception as exc:
            QMessageBox.critical(self, "Error", str(exc))
            return

        self.set_correspondence_rows(self.latest_strict_result["joint_correspondence_rows"])
        self.replace_log(self.latest_strict_result["report_markdown"])

    def export_report(self):
        if not self.latest_strict_result:
            QMessageBox.information(self, "Info", self.tr_text("Run strict consistency check first.", "请先运行严格一致性验证。"))
            return
        filename, _ = QFileDialog.getSaveFileName(
            self,
            self.tr_text("Export Report", "导出报告"),
            "dh_urdf_consistency_report.md",
            "Markdown Files (*.md);;Text Files (*.txt)",
        )
        if not filename:
            return
        with open(filename, "w", encoding="utf-8") as f:
            f.write(self.latest_strict_result["report_markdown"])

    def export_python_template(self):
        if not self.latest_strict_result:
            QMessageBox.information(self, "Info", self.tr_text("Run strict consistency check first.", "请先运行严格一致性验证。"))
            return
        filename, _ = QFileDialog.getSaveFileName(
            self,
            self.tr_text("Export Python Template", "导出 Python 模板"),
            "dh_urdf_verify_template.py",
            "Python Files (*.py)",
        )
        if not filename:
            return
        with open(filename, "w", encoding="utf-8") as f:
            f.write(self.latest_strict_result["python_script_code"])
