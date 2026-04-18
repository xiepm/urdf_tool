#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DH 参数 → YAML → URDF 生成器（适配 Pinocchio）
支持标准 DH（SDH）和改进 DH（MDH / Craig 约定）

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
变换约定对比
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  标准 DH（SDH）:
    A_i = Rz(θ_offset + q) · Tz(d) · Tx(a) · Rx(α)
    参数 θ/d/a/α 均属于当前关节帧 i

  改进 DH（MDH, Craig 约定）:
    A_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_offset + q) · Tz(d)
    参数 α/a 属于前一帧 i-1，θ/d 属于当前帧 i

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
【修复记录】
  Bug 1: DH_TABLE 中 d/a 单位为 mm，但 URDF 要求 m → 已统一改为 m
  Bug 2: DH_CONVENTION = "modified" 但填的是标准DH参数 → 已改为 "standard"
  Bug 3: 无单位注释导致混淆 → 所有参数字段加单位注释
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import math
import xml.etree.ElementTree as ET
from xml.dom import minidom

try:
    import yaml  # type: ignore
except ModuleNotFoundError:
    yaml = None


# ══════════════════════════════════════════════════════════════
#  ===用户配置区（仅需修改此处）===
# ══════════════════════════════════════════════════════════════

ROBOT_NAME  = "dh_robot"
OUTPUT_YAML = "dh_params.yaml"
OUTPUT_URDF = "dh_robot.urdf"

# DH 约定选择：
#   "standard"  —— 标准 DH（SDH）  变换顺序：Rz·Tz·Tx·Rx
#   "modified"  —— 改进 DH（MDH）  变换顺序：Rx·Tx·Rz·Tz（Craig 约定）
# ★ 修复 Bug 2：原来写 "modified" 但参数表是标准DH参数，已改为 "standard"
DH_CONVENTION = "standard"

# ──────────────────────────────────────────────────────────────
# DH 参数表（UR5 标准 DH 参数）
# ──────────────────────────────────────────────────────────────
# 每行 = 一个关节，字段按顺序为：
#
#   joint_name    : 关节名称（字符串）
#   theta_offset  : θ 零偏（rad），通常为 0
#   d             : 沿 z 轴平移（m）   ← ★ 单位 m，非 mm
#   a             : 沿 x 轴平移（m）   ← ★ 单位 m，非 mm
#   alpha         : 绕 x 轴旋转（rad）
#   lower         : 关节角度下限（rad）
#   upper         : 关节角度上限（rad）
#   effort_min    : 最小力矩（N·m）
#   effort_max    : 最大力矩（N·m）
#   vel_min       : 最小角速度（rad/s）
#   vel_max       : 最大角速度（rad/s）

PI = math.pi

# ★ 修复 Bug 1：d/a 原来填的是 mm（如 127.3, 425.0）
#   URDF 使用 m，全部除以 1000
DH_TABLE = [
    #  joint_name  θ_offset   d(m)       a(m)       alpha     lower  upper  eff_min  eff_max  vel_min  vel_max
    ("joint1",     0.0,      0.1273,    0.0,        PI/2,    -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
    ("joint2",     0.0,      0.0,      -0.42500,    0.0,     -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
    ("joint3",     0.0,      0.0,      -0.39225,    0.0,     -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
    ("joint4",     0.0,      0.10915,   0.0,        PI/2,    -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
    ("joint5",     0.0,      0.09465,   0.0,       -PI/2,    -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
    ("joint6",     0.0,      0.0823,    0.0,        0.0,     -PI,    PI,   -150.0,  150.0,   -3.14,   3.14),
]

# 末端工具固定偏移（全零 = 无工具偏移）
TOOL_XYZ = [0.0, 0.0, 0.0]
TOOL_RPY = [0.0, 0.0, 0.0]


# ══════════════════════════════════════════════════════════════
#  内部实现（无需修改）
# ══════════════════════════════════════════════════════════════

_FIELDS = (
    "joint_name", "theta_offset", "d", "a", "alpha",
    "lower", "upper",
    "effort_min", "effort_max",
    "vel_min",    "vel_max",
)

_VALID_CONVENTIONS = {"standard", "modified"}


def _validate():
    assert DH_CONVENTION in _VALID_CONVENTIONS, (
        f"DH_CONVENTION 必须为 'standard' 或 'modified'，当前值：{DH_CONVENTION!r}"
    )
    assert len(DH_TABLE) > 0, "DH_TABLE 不能为空"
    for row in DH_TABLE:
        assert len(row) == len(_FIELDS), (
            f"关节 {row[0]!r} 的参数数量错误，应为 {len(_FIELDS)} 个"
        )
        for field, value in zip(_FIELDS[1:], row[1:]):
            assert isinstance(value, (int, float)), (
                f"关节 {row[0]!r} 的字段 {field!r} 必须是数值，当前值：{value!r}"
            )


def _table_to_dicts(table):
    return [dict(zip(_FIELDS, row)) for row in table]


# ── YAML ───────────────────────────────────────────────────────

def _build_yaml(robot_name, convention, dh_dicts, tool_xyz, tool_rpy):
    joints = []
    for row in dh_dicts:
        joints.append({
            "joint_name":   row["joint_name"],
            "theta_offset": round(row["theta_offset"], 10),
            "d":            round(row["d"],            10),
            "a":            round(row["a"],            10),
            "alpha":        round(row["alpha"],        10),
            "limits": {
                "lower":      round(row["lower"],      10),
                "upper":      round(row["upper"],      10),
                "effort_min": round(row["effort_min"], 10),
                "effort_max": round(row["effort_max"], 10),
                "vel_min":    round(row["vel_min"],    10),
                "vel_max":    round(row["vel_max"],    10),
            },
        })
    return {
        "robot_name":    robot_name,
        "dh_convention": convention,
        "joints":        joints,
        "tool_offset": {
            "xyz": [round(v, 10) for v in tool_xyz],
            "rpy": [round(v, 10) for v in tool_rpy],
        },
    }


def save_yaml(data, path):
    with open(path, "w", encoding="utf-8") as f:
        if yaml is not None:
            yaml.dump(data, f, allow_unicode=True,
                      default_flow_style=False, sort_keys=False)
        else:
            f.write(_to_simple_yaml(data))
    print(f"[✓] YAML 已生成: {path}")


def load_yaml(path):
    if yaml is None:
        raise RuntimeError("当前环境未安装 PyYAML，无法从 YAML 反序列化")
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _yaml_scalar(value):
    if isinstance(value, str):
        return value
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return repr(round(value, 10))
    raise TypeError(f"不支持的 YAML 标量类型: {type(value)!r}")


def _to_simple_yaml(value, indent=0):
    pad = "  " * indent
    if isinstance(value, dict):
        lines = []
        for key, item in value.items():
            if isinstance(item, (dict, list)):
                lines.append(f"{pad}{key}:")
                lines.append(_to_simple_yaml(item, indent + 1))
            else:
                lines.append(f"{pad}{key}: {_yaml_scalar(item)}")
        return "\n".join(lines) + "\n"
    if isinstance(value, list):
        lines = []
        for item in value:
            if isinstance(item, dict):
                lines.append(f"{pad}- {next(iter(item))}: {_yaml_scalar(next(iter(item.values())))}")
                rest = list(item.items())[1:]
                for key, sub in rest:
                    if isinstance(sub, (dict, list)):
                        lines.append(f"{pad}  {key}:")
                        lines.append(_to_simple_yaml(sub, indent + 2))
                    else:
                        lines.append(f"{pad}  {key}: {_yaml_scalar(sub)}")
            elif isinstance(item, list):
                inline = ", ".join(_yaml_scalar(v) for v in item)
                lines.append(f"{pad}- [{inline}]")
            else:
                lines.append(f"{pad}- {_yaml_scalar(item)}")
        return "\n".join(lines) + "\n"
    return f"{pad}{_yaml_scalar(value)}\n"


# ── URDF helpers ───────────────────────────────────────────────

def _fmt3(v):
    return f"{v[0]:.10g} {v[1]:.10g} {v[2]:.10g}"


def _link(root, name):
    ET.SubElement(root, "link", {"name": name})


def _joint(root, name, jtype, parent, child,
           xyz, rpy, axis=None, limit=None):
    j = ET.SubElement(root, "joint", {"name": name, "type": jtype})
    ET.SubElement(j, "parent", {"link": parent})
    ET.SubElement(j, "child",  {"link": child})
    ET.SubElement(j, "origin", {"xyz": _fmt3(xyz), "rpy": _fmt3(rpy)})
    if axis is not None:
        ET.SubElement(j, "axis", {"xyz": _fmt3(axis)})
    if limit is not None:
        effort_bound   = max(abs(limit["effort_min"]), abs(limit["effort_max"]))
        velocity_bound = max(abs(limit["vel_min"]),    abs(limit["vel_max"]))
        ET.SubElement(j, "limit", {
            "lower":    f"{limit['lower']:.10g}",
            "upper":    f"{limit['upper']:.10g}",
            "effort":   f"{effort_bound:.10g}",
            "velocity": f"{velocity_bound:.10g}",
        })


# ── SDH 展开 ────────────────────────────────────────────────────
#   A_i = Rz(θ_offset) · Rz(q) · Tz(d) · Tx(a) · Rx(α)

def _expand_sdh(root, jrow, idx, parent):
    jname   = jrow["joint_name"]
    theta_o = jrow["theta_offset"]
    d       = jrow["d"]
    a       = jrow["a"]
    alpha   = jrow["alpha"]
    lim     = jrow["limits"]

    l_theta = f"{jname}_theta_lnk"
    l_q     = f"{jname}_q_lnk"
    l_d     = f"{jname}_d_lnk"
    l_a     = f"{jname}_a_lnk"
    l_main  = f"link{idx}"

    for lname in (l_theta, l_q, l_d, l_a, l_main):
        _link(root, lname)

    _joint(root, f"{jname}_theta_fixed", "fixed",
           parent, l_theta, [0,0,0], [0,0,theta_o])
    _joint(root, jname, "revolute",
           l_theta, l_q, [0,0,0], [0,0,0],
           axis=[0,0,1], limit=lim)
    _joint(root, f"{jname}_d_fixed", "fixed",
           l_q, l_d, [0,0,d], [0,0,0])
    _joint(root, f"{jname}_a_fixed", "fixed",
           l_d, l_a, [a,0,0], [0,0,0])
    _joint(root, f"{jname}_alpha_fixed", "fixed",
           l_a, l_main, [0,0,0], [alpha,0,0])

    return l_main


# ── MDH 展开 ────────────────────────────────────────────────────
#   A_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_offset + q) · Tz(d)

def _expand_mdh(root, jrow, idx, parent):
    jname   = jrow["joint_name"]
    theta_o = jrow["theta_offset"]
    d       = jrow["d"]
    a       = jrow["a"]
    alpha   = jrow["alpha"]
    lim     = jrow["limits"]

    l_alpha = f"{jname}_alpha_lnk"
    l_a     = f"{jname}_a_lnk"
    l_theta = f"{jname}_theta_lnk"
    l_q     = f"{jname}_q_lnk"
    l_main  = f"link{idx}"

    for lname in (l_alpha, l_a, l_theta, l_q, l_main):
        _link(root, lname)

    _joint(root, f"{jname}_alpha_fixed", "fixed",
           parent, l_alpha, [0,0,0], [alpha,0,0])
    _joint(root, f"{jname}_a_fixed", "fixed",
           l_alpha, l_a, [a,0,0], [0,0,0])
    _joint(root, f"{jname}_theta_fixed", "fixed",
           l_a, l_theta, [0,0,0], [0,0,theta_o])
    _joint(root, jname, "revolute",
           l_theta, l_q, [0,0,0], [0,0,0],
           axis=[0,0,1], limit=lim)
    _joint(root, f"{jname}_d_fixed", "fixed",
           l_q, l_main, [0,0,d], [0,0,0])

    return l_main


# ── 顶层 URDF 构建 ─────────────────────────────────────────────

def _build_urdf(yaml_data):
    convention = yaml_data.get("dh_convention", "standard")
    assert convention in _VALID_CONVENTIONS, \
        f"YAML 中 dh_convention 值无效：{convention!r}"

    expand = _expand_sdh if convention == "standard" else _expand_mdh

    robot = ET.Element("robot", {"name": yaml_data["robot_name"]})
    _link(robot, "base_link")
    parent = "base_link"

    for i, jrow in enumerate(yaml_data["joints"], start=1):
        parent = expand(robot, jrow, i, parent)

    _link(robot, "tool_link")
    tool = yaml_data["tool_offset"]
    _joint(root=robot, name="tool_fixed", jtype="fixed",
           parent=parent, child="tool_link",
           xyz=tool["xyz"], rpy=tool["rpy"])

    return robot


def save_urdf(robot_elem, path):
    rough  = ET.tostring(robot_elem, encoding="utf-8")
    pretty = minidom.parseString(rough).toprettyxml(indent="  ")
    with open(path, "w", encoding="utf-8") as f:
        f.write(pretty)
    print(f"[✓] URDF 已生成: {path}")


# ── 主流程 ─────────────────────────────────────────────────────

def main():
    _validate()

    dh_dicts  = _table_to_dicts(DH_TABLE)
    yaml_data = _build_yaml(ROBOT_NAME, DH_CONVENTION,
                            dh_dicts, TOOL_XYZ, TOOL_RPY)

    save_yaml(yaml_data, OUTPUT_YAML)

    yaml_loaded = load_yaml(OUTPUT_YAML) if yaml is not None else yaml_data
    robot_elem  = _build_urdf(yaml_loaded)
    save_urdf(robot_elem, OUTPUT_URDF)

    conv_label = {"standard": "标准 DH (SDH)", "modified": "改进 DH (MDH)"}
    print(f"    约定       : {conv_label[DH_CONVENTION]}")
    print(f"    机器人名称 : {ROBOT_NAME}")
    print(f"    关节数量   : {len(dh_dicts)} DOF")
    print(f"    输出文件   : {OUTPUT_YAML}, {OUTPUT_URDF}")


if __name__ == "__main__":
    main()
