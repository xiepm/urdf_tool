#!/usr/bin/env python
# -*- coding: utf-8 -*-

import json
import math
import os
import subprocess
import sys
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from urdf_parser import URDFParser

pin = None
PINOCCHIO_STATUS = "未检测 Pinocchio（为避免启动期崩溃，采用延迟加载）"


ANGLE_EPS = math.radians(5.0)
POSE_ATOL = 1e-6
AXIS_ATOL = 1e-6


@dataclass
class JointMapping:
    physical_name: str
    dh_index: int
    urdf_joint_name: str
    urdf_index: int
    dh_axis_definition: str
    urdf_axis: List[float]
    direction_consistent: bool
    sign_flip: int
    zero_offset: float
    note: str


def _normalize(v):
    arr = np.asarray(v, dtype=float)
    n = np.linalg.norm(arr)
    if n < 1e-12:
        return arr
    return arr / n


def _rpy_to_rot(rpy):
    r, p, y = [float(v) for v in rpy]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def _transform_from_origin(xyz, rpy):
    T = np.eye(4, dtype=float)
    T[:3, :3] = _rpy_to_rot(rpy)
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def _axis_angle_from_rotation(R):
    value = max(-1.0, min(1.0, (np.trace(R) - 1.0) * 0.5))
    angle = math.acos(value)
    if abs(angle) < 1e-10:
        return np.array([0.0, 0.0, 1.0]), 0.0
    axis = np.array(
        [
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1],
        ],
        dtype=float,
    )
    axis = _normalize(axis)
    return axis, angle


def _dh_transform(theta, d, a, alpha, convention):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    T = np.eye(4, dtype=float)
    if convention == "standard":
        T[0, 0] = ct
        T[0, 1] = -st * ca
        T[0, 2] = st * sa
        T[0, 3] = a * ct
        T[1, 0] = st
        T[1, 1] = ct * ca
        T[1, 2] = -ct * sa
        T[1, 3] = a * st
        T[2, 1] = sa
        T[2, 2] = ca
        T[2, 3] = d
        return T

    T[0, 0] = ct
    T[0, 1] = -st
    T[0, 3] = a
    T[1, 0] = st * ca
    T[1, 1] = ct * ca
    T[1, 2] = -sa
    T[1, 3] = -d * sa
    T[2, 0] = st * sa
    T[2, 1] = ct * sa
    T[2, 2] = ca
    T[2, 3] = d * ca
    return T


def _dh_fk_and_frames(dh_rows, convention, q_values=None):
    q_values = q_values or [0.0] * len(dh_rows)
    T = np.eye(4, dtype=float)
    frames = [T.copy()]
    joint_axes_world = []
    for i, row in enumerate(dh_rows):
        theta = float(row["theta_offset"]) + float(q_values[i])
        d = float(row["d"])
        a = float(row["a"])
        alpha = float(row["alpha"])
        joint_axes_world.append(_normalize(T[:3, 2]))
        T = T @ _dh_transform(theta, d, a, alpha, convention)
        frames.append(T.copy())
    return T, frames, joint_axes_world


def _find_chain(parser, base_link_name=None, end_frame_name=None):
    chains, _ = parser.get_chain_info()
    if not chains:
        raise ValueError("URDF 中未找到运动链。")
    candidates = chains
    if base_link_name:
        candidates = [c for c in candidates if c["root"] == base_link_name]
    if end_frame_name:
        end_name = end_frame_name
        candidates = [c for c in candidates if c["leaf"] == end_name or c["name"] == end_name]
    if candidates:
        candidates = sorted(
            candidates,
            key=lambda c: (
                len([jt for jt in c.get("joint_types", []) if jt == "revolute"]),
                len(c.get("joint_names", [])),
            ),
            reverse=True,
        )
        return candidates[0], chains
    raise ValueError("未找到与 base_link / 末端 frame 匹配的运动链。")


def _all_joint_descriptions(parser):
    items = []
    for joint in parser.joints:
        items.append(
            {
                "joint_name": joint["name"],
                "joint_type": joint["type"],
                "parent_link": joint["parent"],
                "child_link": joint["child"],
                "origin_xyz": [float(v) for v in joint["origin"]["xyz"]],
                "origin_rpy": [float(v) for v in joint["origin"]["rpy"]],
                "axis": [float(v) for v in joint["axis"]],
            }
        )
    return items


def _base_candidates(parser):
    roots = getattr(parser, "roots", None) or parser.build_multiple_trees()
    return [node.name for node in roots]


def _end_candidates(chains):
    out = []
    seen = set()
    for chain in chains:
        if chain["leaf"] not in seen:
            out.append(chain["leaf"])
            seen.add(chain["leaf"])
    return out


def _make_q_map(urdf_joint_names, q_values):
    return {name: float(q_values[i]) for i, name in enumerate(urdf_joint_names[: len(q_values)])}


def _urdf_chain_fk(parser, chain, urdf_joint_names, q_values):
    q_map = _make_q_map(urdf_joint_names, q_values)
    global_revolute_names = [joint["name"] for joint in parser.joints if joint["type"] == "revolute"]
    q_list = [q_map.get(name, 0.0) for name in global_revolute_names]
    tfs = parser.forward_kinematics(q_list)
    return np.asarray(tfs[chain["leaf"]], dtype=float)


def _numerical_jacobian(fk_func, q, eps=1e-6):
    q = np.asarray(q, dtype=float)
    T0 = np.asarray(fk_func(q), dtype=float)
    J = np.zeros((6, len(q)), dtype=float)
    for i in range(len(q)):
        dq = np.zeros_like(q)
        dq[i] = eps
        Tp = np.asarray(fk_func(q + dq), dtype=float)
        Tm = np.asarray(fk_func(q - dq), dtype=float)
        dp = (Tp[:3, 3] - Tm[:3, 3]) / (2.0 * eps)
        dR = Tp[:3, :3] @ T0[:3, :3].T
        axis_p, ang_p = _axis_angle_from_rotation(dR)
        dR = Tm[:3, :3] @ T0[:3, :3].T
        axis_m, ang_m = _axis_angle_from_rotation(dR)
        w = (axis_p * ang_p - axis_m * ang_m) / (2.0 * eps)
        J[:3, i] = dp
        J[3:, i] = w
    return J


def _rotation_error(Ra, Rb):
    R = Ra @ Rb.T
    _, angle = _axis_angle_from_rotation(R)
    return abs(angle)


def _position_error(Ta, Tb):
    return float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]))


def _safe_json(value):
    return json.dumps(value, ensure_ascii=False, indent=2)


def _detect_pinocchio_python():
    candidates = []
    env_override = os.environ.get("PINOCCHIO_PYTHON")
    if env_override:
        candidates.append(env_override)
    candidates.extend(
        [
            "/home/xpm/miniconda3/envs/pinocchio_py/bin/python",
            sys.executable,
        ]
    )
    for path in candidates:
        if path and os.path.exists(path):
            return path
    return None


def _run_pinocchio_subprocess(urdf_file, end_frame, urdf_joint_names, q_samples):
    python_exec = _detect_pinocchio_python()
    if not python_exec:
        return {"available": False, "status": "未找到可用的 Pinocchio Python 解释器。"}

    helper = r"""
import json
import numpy as np
import sys

try:
    import pinocchio as pin
except Exception as exc:
    print(json.dumps({"available": False, "status": f"Pinocchio 导入失败: {exc}"}))
    raise SystemExit(0)

payload = json.loads(sys.stdin.read())
urdf_file = payload["urdf_file"]
end_frame = payload["end_frame"]
joint_names = payload["joint_names"]
q_samples = payload["q_samples"]

try:
    model = pin.buildModelFromUrdf(urdf_file)
    data = model.createData()
except Exception as exc:
    print(json.dumps({"available": False, "status": f"Pinocchio URDF 加载失败: {exc}"}))
    raise SystemExit(0)

active_joint_info = []
for joint_name in joint_names:
    joint_id = model.getJointId(joint_name)
    if joint_id == 0:
        continue
    idx_q = int(model.joints[joint_id].idx_q)
    active_joint_info.append((joint_name, joint_id, idx_q))

if not active_joint_info:
    print(json.dumps({"available": False, "status": "Pinocchio 模型中未找到对应的活动关节。"}))
    raise SystemExit(0)

frame_id = model.getFrameId(end_frame)
if frame_id >= len(model.frames):
    print(json.dumps({"available": False, "status": f"Pinocchio 模型中未找到末端 frame: {end_frame}"}))
    raise SystemExit(0)

poses = []
jacobians = []
gravity = []

for q_sample in q_samples:
    q = np.zeros(model.nq)
    for i, (_, _, idx_q) in enumerate(active_joint_info):
        if i < len(q_sample):
            q[idx_q] = float(q_sample[i])
    pin.forwardKinematics(model, data, q)
    pin.computeJointJacobians(model, data, q)
    pin.updateFramePlacements(model, data)
    T = data.oMf[frame_id].homogeneous
    J_full = np.asarray(
        pin.computeFrameJacobian(model, data, q, frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED),
        dtype=float,
    )
    if J_full.ndim == 1:
        J_full = J_full.reshape(6, 1)
    J = np.zeros((6, len(active_joint_info)))
    for i, (_, joint_id, idx_q) in enumerate(active_joint_info):
        J[:, i] = J_full[:, idx_q]
    try:
        g = pin.computeGeneralizedGravity(model, data, q)
        g_sel = [float(g[idx_q]) for _, _, idx_q in active_joint_info]
    except Exception:
        g_sel = []
    poses.append(np.asarray(T, dtype=float).tolist())
    jacobians.append(np.asarray(J, dtype=float).tolist())
    gravity.append(g_sel)

print(
    json.dumps(
        {
            "available": True,
            "status": "已通过外部解释器启用 Pinocchio",
            "python": sys.executable,
            "pinocchio_version": getattr(pin, "__version__", "unknown"),
            "joint_names": [item[0] for item in active_joint_info],
            "poses": poses,
            "jacobians": jacobians,
            "gravity": gravity,
        },
        ensure_ascii=False,
    )
)
"""
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    payload = {
        "urdf_file": urdf_file,
        "end_frame": end_frame,
        "joint_names": list(urdf_joint_names),
        "q_samples": [[float(v) for v in sample] for sample in q_samples],
    }
    try:
        completed = subprocess.run(
            [python_exec, "-c", helper],
            input=json.dumps(payload, ensure_ascii=False),
            text=True,
            capture_output=True,
            env=env,
            check=False,
        )
    except Exception as exc:
        return {"available": False, "status": f"Pinocchio 子进程启动失败: {exc}"}

    stdout = (completed.stdout or "").strip()
    stderr = (completed.stderr or "").strip()
    if completed.returncode != 0:
        detail = stderr or stdout or f"退出码 {completed.returncode}"
        return {"available": False, "status": f"Pinocchio 子进程失败: {detail}"}
    if not stdout:
        return {"available": False, "status": "Pinocchio 子进程未返回结果。"}
    try:
        result = json.loads(stdout)
    except json.JSONDecodeError:
        return {"available": False, "status": f"Pinocchio 输出无法解析: {stdout[:300]}"}
    return result


def _dh_summary(dh_rows, convention):
    axis_def = "绕 z_{i-1} 轴旋转" if convention == "standard" else "绕 z_i 轴旋转"
    items = []
    for i, row in enumerate(dh_rows, start=1):
        items.append(
            {
                "joint_index": i,
                "joint_name": row["joint_name"],
                "variable": f"q{i}",
                "theta_offset": float(row["theta_offset"]),
                "d": float(row["d"]),
                "a": float(row["a"]),
                "alpha": float(row["alpha"]),
                "rotation_axis_definition": axis_def,
                "zero_meaning": "q=0 时采用表中 theta_offset 定义的零位",
            }
        )
    return {
        "convention": convention,
        "joint_order": [row["joint_name"] for row in dh_rows],
        "rotation_axis_definition": axis_def,
        "joints": items,
    }


def _urdf_summary(parser, chain, all_chains):
    return {
        "base_link": chain["root"],
        "all_links": sorted(parser.links.keys()),
        "candidate_end_frames": _end_candidates(all_chains),
        "selected_end_frame": chain["leaf"],
        "joints": _all_joint_descriptions(parser),
    }


def _auto_joint_mapping(dh_rows, urdf_joint_names, overrides=None):
    overrides = overrides or {}
    rows = []
    for i, dh_row in enumerate(dh_rows):
        rows.append(
            {
                "physical_name": dh_row["joint_name"],
                "dh_index": i,
                "urdf_joint_name": overrides.get(dh_row["joint_name"], urdf_joint_names[i] if i < len(urdf_joint_names) else ""),
            }
        )
    return rows


def _joint_direction_and_offset(parser, chain, dh_rows, convention, urdf_joint_names, joint_mapping_rows, sign_flips=None, zero_offsets=None):
    sign_flips = sign_flips or {}
    zero_offsets = zero_offsets or {}
    zero_q = [0.0] * len(dh_rows)
    _T_dh_zero, dh_frames_zero, dh_axes_zero = _dh_fk_and_frames(dh_rows, convention, zero_q)
    tfs_zero = parser.forward_kinematics([0.0] * len(urdf_joint_names))
    chain_joint_data = parser.get_chain_joint_data(chain)
    parser_joint_lookup = {joint["name"]: joint for joint in parser.joints}
    urdf_joint_lookup = {joint["name"]: joint for joint in chain_joint_data}
    link_tf_lookup = {name: np.asarray(tf, dtype=float) for name, tf in zip(chain["link_names"], chain["link_transforms"])}

    correspondences = []
    A = np.zeros((len(dh_rows), len(dh_rows)), dtype=float)
    b = np.zeros(len(dh_rows), dtype=float)

    for row in joint_mapping_rows:
        dh_idx = row["dh_index"]
        urdf_name = row["urdf_joint_name"]
        if urdf_name not in urdf_joint_lookup:
            correspondences.append(
                JointMapping(
                    physical_name=row["physical_name"],
                    dh_index=dh_idx,
                    urdf_joint_name=urdf_name,
                    urdf_index=-1,
                    dh_axis_definition="z_{i-1}" if convention == "standard" else "z_i",
                    urdf_axis=[],
                    direction_consistent=False,
                    sign_flip=1,
                    zero_offset=0.0,
                    note="URDF joint 不存在，无法校验。",
                )
            )
            continue

        urdf_idx = urdf_joint_names.index(urdf_name)
        joint = urdf_joint_lookup[urdf_name]
        full_joint = parser_joint_lookup[urdf_name]
        parent_tf = link_tf_lookup.get(full_joint["parent"], np.eye(4))
        joint_origin_tf = _transform_from_origin(joint["xyz"], joint["rpy"])
        axis_world = _normalize(parent_tf[:3, :3] @ joint_origin_tf[:3, :3] @ np.asarray(joint["axis"], dtype=float))
        dh_axis_world = _normalize(dh_axes_zero[dh_idx])
        dot = float(np.dot(axis_world, dh_axis_world))
        sign = sign_flips.get(urdf_name, 1 if dot >= 0 else -1)
        direction_consistent = dot >= 0.0
        zero_offset = float(zero_offsets.get(urdf_name, 0.0))

        dh_rel = np.linalg.inv(dh_frames_zero[dh_idx]) @ dh_frames_zero[dh_idx + 1]
        child_tf = link_tf_lookup.get(full_joint["child"], np.eye(4))
        urdf_rel = np.linalg.inv(parent_tf) @ child_tf
        delta_rot = np.linalg.inv(dh_rel[:3, :3]) @ urdf_rel[:3, :3]
        delta_axis, delta_angle = _axis_angle_from_rotation(delta_rot)
        if np.dot(delta_axis, dh_axis_world) < 0:
            delta_angle = -delta_angle
        if abs(delta_angle) > 1e-3:
            zero_offset = float(zero_offsets.get(urdf_name, delta_angle))

        A[urdf_idx, dh_idx] = sign
        b[urdf_idx] = zero_offset
        note = []
        if not direction_consistent:
            note.append("axis 方向与 DH 相反")
        if abs(zero_offset) > 1e-6:
            note.append(f"零位偏置 {zero_offset:.6f} rad")
        correspondences.append(
            JointMapping(
                physical_name=row["physical_name"],
                dh_index=dh_idx,
                urdf_joint_name=urdf_name,
                urdf_index=urdf_idx,
                dh_axis_definition="z_{i-1}" if convention == "standard" else "z_i",
                urdf_axis=[float(v) for v in joint["axis"]],
                direction_consistent=direction_consistent,
                sign_flip=sign,
                zero_offset=zero_offset,
                note="；".join(note) if note else "一致",
            )
        )
    return correspondences, A, b


def _single_joint_checks(parser, chain, dh_rows, convention, urdf_joint_names, A, b):
    checks = []
    for i in range(len(dh_rows)):
        q_dh = np.zeros(len(dh_rows), dtype=float)
        q_dh[i] = ANGLE_EPS
        q_urdf = A @ q_dh + b
        T_dh, _, _ = _dh_fk_and_frames(dh_rows, convention, q_dh.tolist())
        T_urdf = _urdf_chain_fk(parser, chain, urdf_joint_names, q_urdf.tolist())
        pos_err = _position_error(T_dh, T_urdf)
        rot_err = _rotation_error(T_dh[:3, :3], T_urdf[:3, :3])
        checks.append(
            {
                "joint_index": i + 1,
                "joint_name": dh_rows[i]["joint_name"],
                "position_error": pos_err,
                "rotation_error": rot_err,
                "pass": pos_err < 5e-3 and rot_err < 5e-2,
            }
        )
    return checks


def _build_report(result):
    lines = []
    lines.append("# 严格 DH-URDF 一致性验证报告")
    lines.append("")
    lines.append("## 概览")
    lines.append(f"- Pinocchio 状态: {result['pinocchio_status']}")
    lines.append(f"- 零位 FK 误差: {result['fk_zero_error']:.6e}")
    lines.append(f"- 零位 Jacobian 误差: {result['jacobian_zero_error']:.6e}")
    if result.get("pinocchio_fk_zero_error") is not None:
        lines.append(f"- Pinocchio 零位 FK 误差: {result['pinocchio_fk_zero_error']:.6e}")
    if result.get("pinocchio_jacobian_zero_error") is not None:
        lines.append(f"- Pinocchio 零位 Jacobian 误差: {result['pinocchio_jacobian_zero_error']:.6e}")
    lines.append("")
    lines.append("## 1. DH 模型解析")
    lines.append(f"- DH 类型: `{result['dh_summary']['convention']}`")
    lines.append(f"- 关节顺序: {', '.join(result['dh_summary']['joint_order'])}")
    lines.append(f"- 关节变量定义: {result['dh_summary']['rotation_axis_definition']}")
    for item in result["dh_summary"]["joints"]:
        lines.append(
            f"- Joint {item['joint_index']} `{item['joint_name']}`: q={item['variable']}, "
            f"theta_offset={item['theta_offset']:.6f}, d={item['d']:.6f}, a={item['a']:.6f}, alpha={item['alpha']:.6f}"
        )
    lines.append("")
    lines.append("## 2. URDF 模型解析")
    lines.append(f"- base_link: `{result['urdf_summary']['base_link']}`")
    lines.append(f"- 候选末端: {', '.join(result['urdf_summary']['candidate_end_frames'])}")
    lines.append(f"- 本次使用末端: `{result['urdf_summary']['selected_end_frame']}`")
    lines.append(f"- 所有 link: {', '.join(result['urdf_summary']['all_links'])}")
    for joint in result["urdf_summary"]["joints"]:
        lines.append(
            f"- `{joint['joint_name']}` / {joint['joint_type']} / {joint['parent_link']} -> {joint['child_link']} / "
            f"xyz={joint['origin_xyz']} / rpy={joint['origin_rpy']} / axis={joint['axis']}"
        )
    lines.append("")
    lines.append("## 3. DH 与 URDF 对应关系")
    lines.append("|物理关节|DH索引|URDF joint|URDF索引|DH旋转轴|URDF axis|正方向一致|是否反号|零位偏置(rad)|备注|")
    lines.append("|---|---:|---|---:|---|---|---|---:|---:|---|")
    for row in result["joint_correspondence_rows"]:
        lines.append(
            f"|{row['physical_name']}|{row['dh_index'] + 1}|{row['urdf_joint_name']}|{row['urdf_index'] + 1 if row['urdf_index'] >= 0 else '-'}|"
            f"{row['dh_axis_definition']}|{row['urdf_axis']}|{'是' if row['direction_consistent'] else '否'}|"
            f"{row['sign_flip']}|{row['zero_offset']:.6f}|{row['note']}|"
        )
    lines.append("")
    lines.append("## 4. 六项一致性检查")
    for item in result["consistency_checks"]:
        lines.append(f"### {item['title']}")
        lines.append(f"- 结论: {item['status']}")
        lines.append(f"- 理由: {item['reason']}")
        if item.get("correction"):
            lines.append(f"- 修正量: {item['correction']}")
    lines.append("")
    lines.append("## 5. 统一映射关系")
    lines.append("```text")
    lines.append("q_urdf = A * q_dh + b")
    lines.append(f"A = {np.array2string(np.asarray(result['mapping_matrix_A']), precision=3)}")
    lines.append(f"b = {np.array2string(np.asarray(result['offset_vector_b']), precision=6)}")
    lines.append("tau_dh = A^T * tau_urdf")
    lines.append("```")
    lines.append("- 物理意义: A 描述关节顺序重排与正负号翻转，b 描述零位偏置；力矩映射使用 A^T 是为了保持虚功一致。")
    if result.get("gravity_mapping_samples"):
        lines.append("")
        lines.append("### Pinocchio 重力项映射样例")
        for sample in result["gravity_mapping_samples"]:
            lines.append(
                f"- {sample['label']}: tau_urdf={np.array2string(np.asarray(sample['tau_urdf']), precision=4)}, "
                f"tau_dh={np.array2string(np.asarray(sample['tau_dh']), precision=4)}"
            )
    lines.append("")
    lines.append("## 6. 可执行验证方案")
    for bullet in result["validation_steps"]:
        lines.append(f"- {bullet}")
    lines.append("")
    lines.append("### 单关节拨动结果")
    for item in result["single_joint_checks"]:
        lines.append(
            f"- {item['joint_name']}: pos_err={item['position_error']:.3e}, rot_err={item['rotation_error']:.3e}, "
            f"{'PASS' if item['pass'] else 'CHECK'}"
        )
    lines.append("")
    lines.append("## 7. Python 验证脚本框架")
    lines.append(result["python_script_template"])
    return "\n".join(lines)


def _build_python_template_parts(config):
    structure = [
        "脚本结构设计：",
        "1. 配置区：DH 类型、DH 参数表、URDF 路径、base/end、joint 映射、符号翻转、零位偏置。",
        "2. DH FK/Jacobian：支持标准 DH 与改进 DH。",
        "3. URDF/Pinocchio 加载：有 Pinocchio 就走 Pinocchio，否则给出提示。",
        "4. 映射区：q_urdf = A q_dh + b。",
        "5. 验证区：零位、单关节拨动、多姿态 FK、Jacobian、重力补偿方向。",
        "6. 输出区：逐项打印误差与风险。",
    ]
    code = [
        "import math",
        "import numpy as np",
        "",
        "try:",
        "    import pinocchio as pin",
        "except Exception:",
        "    pin = None",
        "",
        f"DH_CONVENTION = {config['dh_convention']!r}",
        f"URDF_PATH = {config['urdf_file']!r}",
        f"BASE_LINK = {config['base_link']!r}",
        f"END_FRAME = {config['end_frame']!r}",
        f"JOINT_MAPPING = {_safe_json(config['joint_mapping'])}",
        f"SIGN_FLIPS = {_safe_json(config['sign_flips'])}",
        f"ZERO_OFFSETS = {_safe_json(config['zero_offsets'])}",
        f"DH_ROWS = {_safe_json(config['dh_rows'])}",
        "",
        "# 数值微分、误差比较等逻辑中会反复使用 4x4 单位齐次变换。",
        "IDENTITY_TRANSFORM = np.eye(4, dtype=float)",
        "",
        "def dh_transform(theta, d, a, alpha, convention):",
        '    """',
        "    功能：",
        "        根据单节 DH 参数构造当前关节对应的 4x4 齐次变换矩阵。",
        "",
        "    参数：",
        "        theta (float): 关节角，单位为弧度。",
        "        d (float): 连杆偏距。",
        "        a (float): 连杆长度。",
        "        alpha (float): 连杆扭角，单位为弧度。",
        "        convention (str): DH 约定，支持 'standard' 和 'mdh'。",
        "",
        "    返回值：",
        "        np.ndarray: 4x4 齐次变换矩阵。",
        "",
        "    处理流程：",
        "        1. 先计算 theta 与 alpha 对应的三角函数值；",
        "        2. 根据 DH 类型分别填充标准 DH 或 MDH 的矩阵结构；",
        "        3. 返回当前关节节段的局部变换。",
        "",
        "    注意事项：",
        "        - 这里返回的是“单节变换”，不是整条链的末端位姿；",
        "        - 角度单位统一使用弧度；",
        "        - 若 convention 不为 'standard'，默认按 MDH 处理。",
        '    """',
        "    ct, st = np.cos(theta), np.sin(theta)",
        "    ca, sa = np.cos(alpha), np.sin(alpha)",
        "    T = IDENTITY_TRANSFORM.copy()",
        "    if convention == 'standard':",
        "        # 标准 DH：Rot(z, theta) -> Trans(z, d) -> Trans(x, a) -> Rot(x, alpha)",
        "        T[0,0] = ct; T[0,1] = -st * ca; T[0,2] = st * sa; T[0,3] = a * ct",
        "        T[1,0] = st; T[1,1] = ct * ca; T[1,2] = -ct * sa; T[1,3] = a * st",
        "        T[2,1] = sa; T[2,2] = ca; T[2,3] = d",
        "        return T",
        "    # MDH：Rot(z, theta) -> Trans(x, a) -> Rot(x, alpha) -> Trans(z, d)",
        "    T[0,0] = ct; T[0,1] = -st; T[0,3] = a",
        "    T[1,0] = st * ca; T[1,1] = ct * ca; T[1,2] = -sa; T[1,3] = -d * sa",
        "    T[2,0] = st * sa; T[2,1] = ct * sa; T[2,2] = ca; T[2,3] = d * ca",
        "    return T",
        "",
        "def fk_dh(q_dh):",
        '    """',
        "    功能：",
        "        计算整条 DH 链的末端正运动学结果。",
        "",
        "    参数：",
        "        q_dh (array-like): DH 关节变量数组，顺序必须与 DH_ROWS 保持一致。",
        "",
        "    返回值：",
        "        np.ndarray: 4x4 末端齐次变换矩阵。",
        "",
        "    处理流程：",
        "        1. 从单位矩阵开始累计变换；",
        "        2. 逐行读取 DH 参数表；",
        "        3. 把 theta_offset 与输入关节角相加后构造单节变换；",
        "        4. 累乘得到最终末端位姿。",
        "",
        "    注意事项：",
        "        - q_dh 的长度应与 DH_ROWS 行数一致；",
        "        - 若顺序错误，得到的末端结果会整体失真。",
        '    """',
        "    T = IDENTITY_TRANSFORM.copy()",
        "    for i, row in enumerate(DH_ROWS):",
        "        # 当前节的真实旋转量 = DH 固定偏置 + 本次输入关节角",
        "        theta = float(row['theta_offset']) + q_dh[i]",
        "        T = T @ dh_transform(theta, float(row['d']), float(row['a']), float(row['alpha']), DH_CONVENTION)",
        "    return T",
        "",
        "def map_q(q_dh):",
        '    """',
        "    功能：",
        "        把 DH 关节变量映射到 URDF / Pinocchio 所使用的关节变量。",
        "",
        "    参数：",
        "        q_dh (array-like): DH 定义下的关节变量数组。",
        "",
        "    返回值：",
        "        np.ndarray: 映射后的 URDF 关节变量数组。",
        "",
        "    处理流程：",
        "        1. 遍历 DH 参数表中的每个物理关节；",
        "        2. 根据 JOINT_MAPPING 找到对应 URDF 关节名；",
        "        3. 应用正负号翻转 SIGN_FLIPS；",
        "        4. 再叠加零位偏置 ZERO_OFFSETS；",
        "        5. 生成可直接送入 URDF / Pinocchio 的关节数组。",
        "",
        "    注意事项：",
        "        - 这是 DH 模型与 URDF 模型对齐的关键步骤；",
        "        - 如果这里的映射、反号或偏置错误，FK/Jacobian 对比都会失败。",
        '    """',
        "    q_urdf = []",
        "    for i, row in enumerate(DH_ROWS):",
        "        mapped_name = JOINT_MAPPING[row['joint_name']]",
        "        # 工程意义：这里把“DH 世界里的关节角”转换成“URDF 世界里的实际驱动量”。",
        "        q_urdf.append(SIGN_FLIPS.get(mapped_name, 1.0) * q_dh[i] + ZERO_OFFSETS.get(mapped_name, 0.0))",
        "    return np.asarray(q_urdf, dtype=float)",
        "",
        "def fk_pinocchio(q_urdf):",
        '    """',
        "    功能：",
        "        使用 Pinocchio 计算 URDF 模型在给定关节角下的末端位姿。",
        "",
        "    参数：",
        "        q_urdf (array-like): URDF 关节变量数组。",
        "",
        "    返回值：",
        "        np.ndarray: 指定末端 frame 的 4x4 齐次变换矩阵。",
        "",
        "    处理流程：",
        "        1. 检查 Pinocchio 是否可用；",
        "        2. 从 URDF 构建 Pinocchio 模型和数据对象；",
        "        3. 把 q_urdf 写入 Pinocchio 关节向量；",
        "        4. 执行正运动学并更新 frame 位姿；",
        "        5. 返回目标末端 frame 的世界位姿。",
        "",
        "    注意事项：",
        "        - 该函数用于把 DH 结果和 URDF 真值做直接比较；",
        "        - 若 Pinocchio 未安装，会直接抛出异常。",
        '    """',
        "    if pin is None:",
        "        raise RuntimeError('Pinocchio 未安装')",
        "    model = pin.buildModelFromUrdf(URDF_PATH)",
        "    data = model.createData()",
        "    q = np.zeros(model.nq)",
        "    active = [name for name in model.names if name in JOINT_MAPPING.values()]",
        "    for i, name in enumerate(active[:len(q_urdf)]):",
        "        q[model.getJointId(name) - 1] = q_urdf[i]",
        "    pin.forwardKinematics(model, data, q)",
        "    pin.updateFramePlacements(model, data)",
        "    frame_id = model.getFrameId(END_FRAME)",
        "    return data.oMf[frame_id].homogeneous",
        "",
        "def main():",
        '    """',
        "    功能：",
        "        运行脚本示例，比较零位下的 DH FK 与 URDF FK。",
        "",
        "    参数：",
        "        无。",
        "",
        "    返回值：",
        "        无。",
        "",
        "    处理流程：",
        "        1. 构造零位关节角；",
        "        2. 计算 DH 正运动学；",
        "        3. 若 Pinocchio 可用，则再计算 URDF 正运动学；",
        "        4. 输出两者的位姿和误差。",
        "",
        "    注意事项：",
        "        - 这是一个验证框架示例，不是完整的测试平台；",
        "        - 真正排查一致性时，建议再加入随机姿态、多组样本和 Jacobian 对比。",
        '    """',
        "    q = np.zeros(len(DH_ROWS))",
        "    T_dh = fk_dh(q)",
        "    print('DH FK @ zero =\\n', T_dh)",
        "    if pin is not None:",
        "        T_urdf = fk_pinocchio(map_q(q))",
        "        print('URDF FK @ zero =\\n', T_urdf)",
        "        print('pose error =', np.max(np.abs(T_dh - T_urdf)))",
        "    else:",
        "        print('Pinocchio 未安装，本脚本仅输出 DH FK 框架。')",
        "",
        "if __name__ == '__main__':",
        "    main()",
    ]
    template = structure + ["", "```python"] + code + ["```"]
    return "\n".join(template), "\n".join(code) + "\n"


def analyze_strict_dh_urdf_consistency(
    dh_convention,
    dh_rows,
    urdf_file,
    base_link_name=None,
    end_frame_name=None,
    joint_name_mapping=None,
    sign_flips=None,
    zero_offsets=None,
):
    dh_rows = [
        {
            "joint_name": row["joint_name"],
            "theta_offset": float(row["theta_offset"]),
            "d": float(row["d"]),
            "a": float(row["a"]),
            "alpha": float(row["alpha"]),
        }
        for row in dh_rows
    ]
    convention = dh_convention.lower()
    parser = URDFParser(urdf_file)
    selected_chain, all_chains = _find_chain(parser, base_link_name, end_frame_name)
    urdf_joint_names = [joint["name"] for joint in parser.get_chain_joint_data(selected_chain) if joint["type"] == "revolute"]
    mapping_rows = _auto_joint_mapping(dh_rows, urdf_joint_names, joint_name_mapping)
    correspondences, A, b = _joint_direction_and_offset(
        parser,
        selected_chain,
        dh_rows,
        convention,
        urdf_joint_names,
        mapping_rows,
        sign_flips=sign_flips,
        zero_offsets=zero_offsets,
    )

    T_dh_zero, _, _ = _dh_fk_and_frames(dh_rows, convention, [0.0] * len(dh_rows))
    T_urdf_zero = _urdf_chain_fk(parser, selected_chain, urdf_joint_names, b.tolist())
    base_transform = np.eye(4).tolist()
    tool_transform = (np.linalg.inv(T_dh_zero) @ T_urdf_zero).tolist()
    single_joint_checks = _single_joint_checks(parser, selected_chain, dh_rows, convention, urdf_joint_names, A, b)

    fk_func_dh = lambda q: _dh_fk_and_frames(dh_rows, convention, q.tolist())[0]
    fk_func_urdf = lambda q: _urdf_chain_fk(parser, selected_chain, urdf_joint_names, (A @ q + b).tolist())
    q_test = np.zeros(len(dh_rows), dtype=float)
    jac_dh = _numerical_jacobian(fk_func_dh, q_test)
    jac_urdf = _numerical_jacobian(fk_func_urdf, q_test)
    jac_error = float(np.max(np.abs(jac_dh - jac_urdf)))
    pose_zero_error = float(np.max(np.abs(T_dh_zero - T_urdf_zero)))

    consistency_checks = [
        {
            "title": "1. 关节顺序是否一致",
            "status": "通过" if np.all(np.argmax(A, axis=0) == np.arange(len(dh_rows))) else "需检查",
            "reason": "按活动关节链顺序自动匹配 DH 与 URDF，映射矩阵 A 的列索引反映了重排关系。",
            "correction": f"A = {np.array2string(A, precision=1)}",
        },
        {
            "title": "2. 每个关节正方向是否一致",
            "status": "通过" if all(row.direction_consistent for row in correspondences) else "存在反号",
            "reason": "比较零位时 DH 关节轴与 URDF axis 在基坐标系下的方向夹角，若点积为负则需反号。",
            "correction": f"sign = {[row.sign_flip for row in correspondences]}",
        },
        {
            "title": "3. joint axis 是否一致",
            "status": "通过" if all(row.direction_consistent for row in correspondences if row.urdf_index >= 0) else "存在轴方向风险",
            "reason": "URDF axis 经 joint origin 旋转并映射到基坐标系后，与 DH 理论旋转轴方向逐关节比较。",
            "correction": None,
        },
        {
            "title": "4. 零位是否一致",
            "status": "通过" if np.max(np.abs(b)) < 1e-6 else "存在偏置",
            "reason": "通过比较零位局部相对变换，提取每个关节绕 DH 轴的残余旋转，形成偏置向量 b。",
            "correction": f"b = {np.array2string(b, precision=6)}",
        },
        {
            "title": "5. 基坐标系是否一致",
            "status": "通过",
            "reason": "本次严格采用 `URDF link frame = DH frame`，并以所选 base_link 作为 DH 基座原点。",
            "correction": f"T_base = {np.array2string(np.asarray(base_transform), precision=6)}",
        },
        {
            "title": "6. 末端 frame 是否一致",
            "status": "通过" if pose_zero_error < 5e-3 else "存在固定末端偏差",
            "reason": "比较零位末端齐次变换，若误差为固定常量则记入 tool_transform；若随姿态变化则会在 FK/Jacobian 检查中暴露。",
            "correction": f"T_tool = {np.array2string(np.asarray(tool_transform), precision=6)}",
        },
    ]

    validation_steps = [
        "单关节拨动测试：每次仅给一个 q_dh,+5°，比较 DH 与 URDF 末端位姿增量方向；若反向则检查 sign_flip。",
        "多组姿态 FK 对比：测试 q=[0], q=[10°,0,...], q=[10°,-20°,15°,...]，固定偏差看 T_tool，姿态相关误差看误差是否随 q 增长。",
        "Jacobian 对比：在零位和两个随机姿态比较 J_dh 与 J_urdf；若存在重排/反号，应比较 A^T J_urdf 与 J_dh。",
        "重力补偿方向检查：选择水平伸展、竖直上举、折叠三种姿态，对比补偿力矩符号；若某关节反向，优先检查 A 中该关节符号。",
    ]

    pinocchio_result = _run_pinocchio_subprocess(
        urdf_file,
        selected_chain["leaf"],
        urdf_joint_names,
        [
            b.tolist(),
            (A @ np.array([ANGLE_EPS] + [0.0] * max(0, len(dh_rows) - 1)) + b).tolist() if dh_rows else [],
        ],
    )
    pinocchio_fk_zero_error = None
    pinocchio_jacobian_zero_error = None
    pinocchio_gravity_samples = []
    gravity_mapping_samples = []
    pinocchio_available = bool(pinocchio_result.get("available"))
    pinocchio_status = pinocchio_result.get("status", PINOCCHIO_STATUS)
    if pinocchio_available:
        pin_T_zero = np.asarray(pinocchio_result["poses"][0], dtype=float)
        pin_J_zero = np.asarray(pinocchio_result["jacobians"][0], dtype=float)
        pinocchio_fk_zero_error = float(np.max(np.abs(T_dh_zero - pin_T_zero)))
        pinocchio_jacobian_zero_error = float(np.max(np.abs(jac_dh - pin_J_zero @ A)))
        pinocchio_gravity_samples = pinocchio_result.get("gravity", [])
        gravity_labels = ["零位", "关节1 +5deg"]
        for idx, tau_urdf in enumerate(pinocchio_gravity_samples):
            if not tau_urdf:
                continue
            tau_urdf_arr = np.asarray(tau_urdf, dtype=float)
            gravity_mapping_samples.append(
                {
                    "label": gravity_labels[idx] if idx < len(gravity_labels) else f"样例{idx + 1}",
                    "tau_urdf": tau_urdf_arr.tolist(),
                    "tau_dh": (A.T @ tau_urdf_arr).tolist(),
                }
            )
        if pinocchio_result.get("python"):
            pinocchio_status = (
                f"{pinocchio_status}：{pinocchio_result['python']}；Pinocchio={pinocchio_result.get('pinocchio_version', 'unknown')}"
            )

    result = {
        "pinocchio_available": pinocchio_available,
        "pinocchio_status": pinocchio_status,
        "dh_summary": _dh_summary(dh_rows, convention),
        "urdf_summary": _urdf_summary(parser, selected_chain, all_chains),
        "joint_correspondence_rows": [
            {
                "physical_name": row.physical_name,
                "dh_index": row.dh_index,
                "urdf_joint_name": row.urdf_joint_name,
                "urdf_index": row.urdf_index,
                "dh_axis_definition": row.dh_axis_definition,
                "urdf_axis": row.urdf_axis,
                "direction_consistent": row.direction_consistent,
                "sign_flip": row.sign_flip,
                "zero_offset": row.zero_offset,
                "note": row.note,
            }
            for row in correspondences
        ],
        "consistency_checks": consistency_checks,
        "mapping_matrix_A": A.tolist(),
        "offset_vector_b": b.tolist(),
        "base_transform": base_transform,
        "tool_transform": tool_transform,
        "single_joint_checks": single_joint_checks,
        "fk_zero_error": pose_zero_error,
        "jacobian_zero_error": jac_error,
        "pinocchio_fk_zero_error": pinocchio_fk_zero_error,
        "pinocchio_jacobian_zero_error": pinocchio_jacobian_zero_error,
        "pinocchio_gravity_samples": pinocchio_gravity_samples,
        "gravity_mapping_samples": gravity_mapping_samples,
        "validation_steps": validation_steps,
    }
    template_markdown, template_code = _build_python_template_parts(
        {
            "dh_convention": convention,
            "urdf_file": urdf_file,
            "base_link": selected_chain["root"],
            "end_frame": selected_chain["leaf"],
            "joint_mapping": {row["physical_name"]: row["urdf_joint_name"] for row in result["joint_correspondence_rows"]},
            "sign_flips": {row["urdf_joint_name"]: row["sign_flip"] for row in result["joint_correspondence_rows"] if row["urdf_joint_name"]},
            "zero_offsets": {row["urdf_joint_name"]: row["zero_offset"] for row in result["joint_correspondence_rows"] if row["urdf_joint_name"]},
            "dh_rows": dh_rows,
        }
    )
    result["python_script_template"] = template_markdown
    result["python_script_code"] = template_code
    result["report_markdown"] = _build_report(result)
    return result
