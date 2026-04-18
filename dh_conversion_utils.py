#!/usr/bin/env python
# -*- coding: utf-8 -*-

import math
import os
import tempfile
import xml.etree.ElementTree as ET
from typing import Iterable

import numpy as np

from codegen.forward_kinematics import FK_SYM
from third_parties import dh_to_urdf
from urdf_parser import URDFParser


JOINT_FIELDS = (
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
)

DEFAULT_LIMITS = {
    "lower": -math.pi,
    "upper": math.pi,
    "effort_min": -150.0,
    "effort_max": 150.0,
    "vel_min": -3.14,
    "vel_max": 3.14,
}

DEFAULT_TOOL_XYZ = [0.0, 0.0, 0.0]
DEFAULT_TOOL_RPY = [0.0, 0.0, 0.0]


def _as_float(value, default=0.0):
    if value in (None, ""):
        return float(default)
    return float(value)


def _normalize_joint_row(row, index):
    joint_name = row.get("joint_name") or f"joint{index + 1}"
    out = {"joint_name": joint_name}
    for key in ("theta_offset", "d", "a", "alpha"):
        out[key] = _as_float(row.get(key), 0.0)
    for key, default in DEFAULT_LIMITS.items():
        out[key] = _as_float(row.get(key), default)
    return out


def normalize_joint_rows(rows):
    if not rows:
        raise ValueError("DH table is empty.")
    return [_normalize_joint_row(row, i) for i, row in enumerate(rows)]


def joint_rows_to_parameters(rows):
    normalized = normalize_joint_rows(rows)
    return [
        [row["theta_offset"], row["d"], row["a"], row["alpha"]]
        for row in normalized
    ]


def generate_urdf_from_dh(
    robot_name,
    convention,
    joint_rows,
    output_urdf,
    output_yaml=None,
    tool_xyz=None,
    tool_rpy=None,
):
    convention = convention.lower()
    if convention not in {"standard", "modified"}:
        raise ValueError(f"Unsupported DH convention: {convention}")

    tool_xyz = list(tool_xyz if tool_xyz is not None else DEFAULT_TOOL_XYZ)
    tool_rpy = list(tool_rpy if tool_rpy is not None else DEFAULT_TOOL_RPY)
    normalized_rows = normalize_joint_rows(joint_rows)
    yaml_data = dh_to_urdf._build_yaml(
        robot_name=robot_name or "dh_robot",
        convention=convention,
        dh_dicts=normalized_rows,
        tool_xyz=tool_xyz,
        tool_rpy=tool_rpy,
    )
    if output_yaml:
        dh_to_urdf.save_yaml(yaml_data, output_yaml)
    robot_elem = dh_to_urdf._build_urdf(yaml_data)
    dh_to_urdf.save_urdf(robot_elem, output_urdf)
    return {
        "robot_name": yaml_data["robot_name"],
        "convention": convention,
        "joint_rows": normalized_rows,
        "tool_xyz": tool_xyz,
        "tool_rpy": tool_rpy,
        "output_urdf": output_urdf,
        "output_yaml": output_yaml,
    }


def _select_primary_chain(parser):
    chains, _trees = parser.get_chain_info()
    if not chains:
        raise ValueError("No kinematic chain found in URDF.")
    chains = sorted(
        chains,
        key=lambda chain: (
            len([jt for jt in chain.get("joint_types", []) if jt == "revolute"]),
            len(chain.get("joint_names", [])),
        ),
        reverse=True,
    )
    return chains[0]


def _tool_transform_to_xyz_rpy(tool_transform):
    T = np.asarray(tool_transform, dtype=float)
    xyz = T[:3, 3].tolist()
    R = T[:3, :3]
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-9
    if not singular:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return xyz, [roll, pitch, yaw]


def extract_dh_from_urdf(urdf_file, convention="standard"):
    parser = URDFParser(urdf_file)
    chain = _select_primary_chain(parser)
    convention = convention.lower()
    if convention == "modified":
        params = parser.get_mdh_parameters(chain)[3]
    else:
        params = parser.get_standard_dh_parameters(chain)
    params = [[float(v) for v in row] for row in params]
    joint_data = [
        joint for joint in parser.get_chain_joint_data(chain)
        if joint.get("type") == "revolute"
    ]
    rows = []
    for i, param in enumerate(params):
        joint_name = joint_data[i]["name"] if i < len(joint_data) else f"joint{i + 1}"
        row = {"joint_name": joint_name}
        row["theta_offset"], row["d"], row["a"], row["alpha"] = param
        row.update(DEFAULT_LIMITS)
        rows.append(row)
    calibration = parser.get_dh_calibration(chain, convention=convention)
    tool_xyz, tool_rpy = _tool_transform_to_xyz_rpy(calibration["tool_transform"])
    return {
        "chain": chain,
        "joint_rows": rows,
        "joint_parameters": params,
        "tool_xyz": tool_xyz,
        "tool_rpy": tool_rpy,
        "calibration": calibration,
        "parser": parser,
    }


def _compare_parameter_tables(expected, actual):
    max_error = 0.0
    details = []
    for i, (left, right) in enumerate(zip(expected, actual), start=1):
        row_errors = [abs(float(a) - float(b)) for a, b in zip(left, right)]
        row_max = max(row_errors) if row_errors else 0.0
        max_error = max(max_error, row_max)
        details.append((i, row_errors, row_max))
    return max_error, details


def _parse_vec3(text):
    if not text:
        return [0.0, 0.0, 0.0]
    return [float(x) for x in text.strip().split()]


def _rx4(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)


def _ry4(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)


def _rz4(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def _rpy_transform(rpy, xyz):
    T = np.eye(4, dtype=float)
    T[:3, :3] = (_rz4(rpy[2]) @ _ry4(rpy[1]) @ _rx4(rpy[0]))[:3, :3]
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def _rodrigues(axis, q):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-12:
        return np.eye(4, dtype=float)
    axis = axis / norm
    ux, uy, uz = axis
    c, s = math.cos(q), math.sin(q)
    R = np.array(
        [
            [c + ux * ux * (1 - c), ux * uy * (1 - c) - uz * s, ux * uz * (1 - c) + uy * s],
            [uy * ux * (1 - c) + uz * s, c + uy * uy * (1 - c), uy * uz * (1 - c) - ux * s],
            [uz * ux * (1 - c) - uy * s, uz * uy * (1 - c) + ux * s, c + uz * uz * (1 - c)],
        ],
        dtype=float,
    )
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    return T


def _load_open_chain_joints(urdf_file):
    root = ET.parse(urdf_file).getroot()
    by_parent = {}
    child_links = set()
    parent_links = set()
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        axis = joint.find("axis")
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        item = {
            "name": joint.get("name"),
            "type": joint.get("type", "fixed"),
            "parent": parent.get("link"),
            "child": child.get("link"),
            "xyz": _parse_vec3(origin.get("xyz") if origin is not None else "0 0 0"),
            "rpy": _parse_vec3(origin.get("rpy") if origin is not None else "0 0 0"),
            "axis": _parse_vec3(axis.get("xyz") if axis is not None else "0 0 1"),
        }
        by_parent.setdefault(item["parent"], []).append(item)
        child_links.add(item["child"])
        parent_links.add(item["parent"])
    roots = list(parent_links - child_links)
    if not roots:
        raise ValueError("Unable to identify URDF root link.")
    current = roots[0]
    chain = []
    visited = set()
    while True:
        next_joints = [joint for joint in by_parent.get(current, []) if joint["name"] not in visited]
        if not next_joints:
            break
        joint = next_joints[0]
        visited.add(joint["name"])
        chain.append(joint)
        current = joint["child"]
    return chain


def _fk_from_urdf_chain(urdf_file, q_values):
    T = np.eye(4, dtype=float)
    for joint in _load_open_chain_joints(urdf_file):
        T = T @ _rpy_transform(joint["rpy"], joint["xyz"])
        if joint["type"] == "revolute" and joint["name"] in q_values:
            T = T @ _rodrigues(joint["axis"], q_values[joint["name"]])
    return T


def _verify_fk_against_urdf(urdf_file, dh_parameters, convention, tool_transform=None, samples=20):
    fk = FK_SYM(dh_parameters, convention=convention, tool_transform=tool_transform)
    chain = _load_open_chain_joints(urdf_file)
    revolute_names = [joint["name"] for joint in chain if joint["type"] == "revolute"]
    tests = [
        np.zeros(len(dh_parameters), dtype=float),
        np.array([0.0, -math.pi / 2, 0.0, 0.0, 0.0, 0.0][: len(dh_parameters)], dtype=float),
    ]
    rng = np.random.default_rng(42)
    for _ in range(samples):
        tests.append(rng.uniform(-math.pi, math.pi, len(dh_parameters)))
    worst = 0.0
    for q in tests:
        q_values = {name: float(q[i]) for i, name in enumerate(revolute_names[: len(q)])}
        urdf_fk = _fk_from_urdf_chain(urdf_file, q_values)
        dh_fk = np.asarray(fk.calc_fk(*q.tolist()), dtype=float)
        worst = max(worst, float(np.max(np.abs(dh_fk - urdf_fk))))
    return worst


def verify_dh_to_urdf(robot_name, convention, joint_rows):
    normalized_rows = normalize_joint_rows(joint_rows)
    dh_parameters = joint_rows_to_parameters(normalized_rows)
    convention = convention.lower()
    with tempfile.TemporaryDirectory(prefix="urdfly_dh_verify_") as tmpdir:
        urdf_path = os.path.join(tmpdir, "generated.urdf")
        yaml_path = os.path.join(tmpdir, "generated.yaml")
        generate_urdf_from_dh(
            robot_name=robot_name,
            convention=convention,
            joint_rows=normalized_rows,
            output_urdf=urdf_path,
            output_yaml=yaml_path,
        )
        extracted = extract_dh_from_urdf(urdf_path, convention=convention)
        recovered = extracted["joint_parameters"]
        max_param_error, details = _compare_parameter_tables(dh_parameters, recovered)
        fk_error = _verify_fk_against_urdf(
            urdf_file=urdf_path,
            dh_parameters=dh_parameters,
            convention=convention,
        )
        param_check_supported = convention == "standard"
        success = fk_error < 1e-6 and (
            not param_check_supported
            or (len(dh_parameters) == len(recovered) and max_param_error < 1e-4)
        )
        return {
            "success": success,
            "generated_urdf": urdf_path,
            "generated_yaml": yaml_path,
            "input_parameters": dh_parameters,
            "recovered_parameters": recovered,
            "max_param_error": max_param_error,
            "fk_error": fk_error,
            "details": details,
            "param_check_supported": param_check_supported,
        }


def verify_urdf_to_dh(urdf_file, convention="standard"):
    extracted = extract_dh_from_urdf(urdf_file, convention=convention)
    rows = extracted["joint_rows"]
    with tempfile.TemporaryDirectory(prefix="urdfly_urdf_verify_") as tmpdir:
        regen_urdf = os.path.join(tmpdir, "roundtrip.urdf")
        regen_yaml = os.path.join(tmpdir, "roundtrip.yaml")
        generate_urdf_from_dh(
            robot_name=os.path.splitext(os.path.basename(urdf_file))[0],
            convention=convention,
            joint_rows=rows,
            output_urdf=regen_urdf,
            output_yaml=regen_yaml,
            tool_xyz=extracted["tool_xyz"],
            tool_rpy=extracted["tool_rpy"],
        )
        dh_parameters = joint_rows_to_parameters(rows)
        tool_transform = extracted["calibration"]["tool_transform"]
        original_fk_error = _verify_fk_against_urdf(
            urdf_file=urdf_file,
            dh_parameters=dh_parameters,
            convention=convention,
            tool_transform=tool_transform,
        )
        roundtrip_fk_error = _verify_fk_against_urdf(
            urdf_file=regen_urdf,
            dh_parameters=dh_parameters,
            convention=convention,
        )
        primary_success = original_fk_error < 1e-3
        roundtrip_success = roundtrip_fk_error < 1e-6
        success = primary_success
        return {
            "success": success,
            "primary_success": primary_success,
            "roundtrip_success": roundtrip_success,
            "joint_rows": rows,
            "generated_urdf": regen_urdf,
            "generated_yaml": regen_yaml,
            "tool_xyz": extracted["tool_xyz"],
            "tool_rpy": extracted["tool_rpy"],
            "original_fk_error": original_fk_error,
            "roundtrip_fk_error": roundtrip_fk_error,
            "chain_name": extracted["chain"]["name"],
        }
