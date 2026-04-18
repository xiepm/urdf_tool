#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
URDF → 标准 DH 参数提取器（独立可运行版）

核心方法：
  对于展开式 URDF（dh_to_urdf.py 生成），每个 DH 关节结构为：
    prev_link_i
      └─ {j}_theta_fixed → theta_lnk → {j}(revolute) → q_lnk
                         → d_fixed → d_lnk → a_fixed → a_lnk
                         → alpha_fixed → link_i

  标准 DH 矩阵：A = Rz(θ)·Tz(d)·Tx(a)·Rx(α)
  矩阵元素对应关系（q=0时）：
    T[2,3] = d
    T[0,3]/cosθ = a  (或直接用 T[0,3], T[1,3] 求 a 和 θ)
    atan2(T[1,0], T[0,0]) = θ
    atan2(T[2,1], T[2,2]) = α

  所以做法：
    1. 计算 link_to_prev = inv(T_prev_link) @ T_curr_link
    2. 直接从矩阵元素读出 d, θ, a, α
"""

from __future__ import annotations
import math
import sys
import xml.etree.ElementTree as ET
import numpy as np


def _parse_vec3(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3, dtype=float)
    return np.array([float(x) for x in text.strip().split()], dtype=float)


def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def get_extrinsic_rotation(rpy: np.ndarray) -> np.ndarray:
    r, p, y = [float(v) for v in rpy]
    return _rz(y) @ _ry(p) @ _rx(r)


def inv_tf(tf: np.ndarray) -> np.ndarray:
    rot = tf[0:3, 0:3]
    trans = tf[0:3, 3]
    out = np.eye(4, dtype=float)
    out[0:3, 0:3] = rot.T
    out[0:3, 3] = -(rot.T @ trans)
    return out


def get_urdf_root(urdf_file: str) -> ET.Element:
    return ET.parse(urdf_file).getroot()


def process_joint(joint_el: ET.Element) -> tuple[str, dict]:
    name = joint_el.get('name')
    if not name:
        raise ValueError('joint 缺少 name 属性')
    origin = joint_el.find('origin')
    axis = joint_el.find('axis')
    parent = joint_el.find('parent')
    child = joint_el.find('child')
    return name, {
        'type': joint_el.get('type', 'fixed'),
        'xyz': _parse_vec3(origin.get('xyz') if origin is not None else None),
        'rpy': _parse_vec3(origin.get('rpy') if origin is not None else None),
        'axis': _parse_vec3(axis.get('xyz') if axis is not None else '0 0 1'),
        'parent': parent.get('link') if parent is not None else None,
        'child': child.get('link') if child is not None else None,
    }


# ══════════════════════════════════════════════════════════════
#  轻量节点树（替代 anytree）
# ══════════════════════════════════════════════════════════════

class Node:
    def __init__(self, id: str, node_type: str):
        self.id = id
        self.type = node_type
        self.parent: Node | None = None
        self._children: list[Node] = []

    @property
    def children(self): return self._children

    def add_child(self, child: Node):
        child.parent = self
        self._children.append(child)

    @property
    def is_leaf(self): return len(self._children) == 0

    @property
    def is_root(self): return self.parent is None

    def level_order(self) -> list[Node]:
        result, queue = [], [self]
        while queue:
            n = queue.pop(0)
            result.append(n)
            queue.extend(n.children)
        return result

    def __repr__(self): return f"Node({self.id!r}, {self.type!r})"


# ══════════════════════════════════════════════════════════════
#  主类
# ══════════════════════════════════════════════════════════════

class GenerateDhParams:

    def __init__(self, urdf_file: str, verbose: bool = False):
        self.urdf_file = urdf_file
        self.verbose = verbose
        self.urdf_links: dict[str, dict] = {}
        self.urdf_joints: dict[str, dict] = {}
        self.root_node: Node | None = None

    # ── 解析 URDF ─────────────────────────────────────────────

    def parse_urdf(self) -> None:
        urdf_root = get_urdf_root(self.urdf_file)
        all_nodes: dict[str, Node] = {}

        for child in urdf_root:
            if child.tag == 'link':
                name = child.get('name')
                self.urdf_links[name] = {
                    'rel_tf': np.eye(4), 'abs_tf': np.eye(4),
                    'dh_tf': np.eye(4),  'abs_dh_tf': np.eye(4),
                    'dh_found': False,
                }
                all_nodes[name] = Node(name, 'link')

        for child in urdf_root:
            if child.tag == 'joint':
                jname, jdata = process_joint(child)
                self.urdf_joints[jname] = jdata
                jnode = Node(jname, 'joint')
                all_nodes[jname] = jnode
                p = all_nodes.get(jdata['parent'])
                c = all_nodes.get(jdata['child'])
                if p: p.add_child(jnode)
                if c: jnode.add_child(c)

        roots = [n for n in all_nodes.values() if n.is_root and n.type == 'link']
        if len(roots) != 1:
            print(f'Error: Expected 1 root link, found {len(roots)}', file=sys.stderr)
            return
        self.root_node = roots[0]
        self.urdf_links[self.root_node.id]['dh_found'] = True

    # ── 计算所有 link 的世界绝对变换 ──────────────────────────

    def calculate_tfs_in_world_frame(self) -> None:
        for node in self.root_node.level_order():
            if node.type != 'link' or node.is_root:
                continue
            joint_node  = node.parent
            parent_link = joint_node.parent
            parent_abs  = self.urdf_links[parent_link.id]['abs_tf']
            jinfo = self.urdf_joints[joint_node.id]
            tf = np.eye(4)
            tf[0:3, 0:3] = get_extrinsic_rotation(jinfo['rpy'])
            tf[0:3, 3]   = jinfo['xyz']
            self.urdf_links[node.id]['rel_tf'] = tf
            self.urdf_links[node.id]['abs_tf'] = parent_abs @ tf

    # ── 核心：直接从变换矩阵分解 DH 参数 ─────────────────────

    @staticmethod
    def _matrix_to_sdh(A: np.ndarray) -> tuple[float, float, float, float]:
        """
        从标准 DH 矩阵 A = Rz(θ)·Tz(d)·Tx(a)·Rx(α) 反解参数。

        矩阵结构：
          [cθ  -sθ·cα   sθ·sα   a·cθ]
          [sθ   cθ·cα  -cθ·sα   a·sθ]
          [0    sα      cα      d   ]
          [0    0       0       1   ]
        """
        d     = float(A[2, 3])
        theta = math.atan2(float(A[1, 0]), float(A[0, 0]))
        alpha = math.atan2(float(A[2, 1]), float(A[2, 2]))

        # a：从平移部分反解
        ct = math.cos(theta)
        st = math.sin(theta)
        # a*cθ = T[0,3]，a*sθ = T[1,3]
        if abs(ct) > abs(st):
            a = float(A[0, 3]) / ct if abs(ct) > 1e-9 else 0.0
        else:
            a = float(A[1, 3]) / st if abs(st) > 1e-9 else 0.0

        return d, theta, a, alpha

    # ── 沿 fixed 链找 link_i ──────────────────────────────────

    def _follow_to_link_i(self, active_jnode: Node) -> str:
        """
        从活动关节出发，沿 fixed 子链走到 link_i（DH 帧落点）。
        link_i 的标志：它是"后代中存在活动关节"的最远 link，
        且它的直接子关节不是活动关节（否则就是 q_lnk）。

        展开式路径：
          revolute → q_lnk → d_fixed → d_lnk → a_fixed → a_lnk
                           → alpha_fixed → link_i → (theta_fixed → ... → 下一revolute)

        策略：走完所有 fixed，在遇到"子关节是 fixed 但其子 link 紧跟活动关节"时停下。
        """
        cur = active_jnode.children[0]  # q_lnk

        for _ in range(30):
            if cur.is_leaf:
                break
            child_joints = [c for c in cur.children if c.type == 'joint']
            if not child_joints:
                break
            nj = child_joints[0]
            nj_type = self.urdf_joints[nj.id]['type']

            # 当前 link 的直接子就是活动关节 → 当前 link 是目标
            if nj_type in ('revolute', 'prismatic'):
                break

            # 走进 fixed 到子 link
            nl_list = [c for c in nj.children if c.type == 'link']
            if not nl_list:
                break
            nl = nl_list[0]

            # 检查从 nl 出发，沿单链到下一个活动关节需要几步
            steps = self._steps_to_active(nl)

            if steps <= 2:
                # nl = link_i（再往前就到下一 revolute 了）
                cur = nl
                break

            cur = nl

        return cur.id

    def _steps_to_active(self, link_node: Node) -> int:
        """从 link_node 沿第一条关节链向下，返回到下一个活动关节的关节步数。"""
        cur = link_node
        steps = 0
        for _ in range(15):
            if cur.is_leaf:
                return 999
            cj_list = [c for c in cur.children if c.type == 'joint']
            if not cj_list:
                return 999
            cj = cj_list[0]
            steps += 1
            if self.urdf_joints[cj.id]['type'] in ('revolute', 'prismatic'):
                return steps
            nl = [c for c in cj.children if c.type == 'link']
            if not nl:
                return 999
            cur = nl[0]
        return 999

    # ── 主提取流程 ────────────────────────────────────────────

    def calculate_dh_params(self) -> list[list[float]]:
        robot_dh_params = []

        active_joints = [
            n for n in self.root_node.level_order()
            if n.type == 'joint'
            and self.urdf_joints[n.id]['type'] in ('revolute', 'prismatic')
        ]
        self._dbg(f'活动关节: {[n.id for n in active_joints]}')

        prev_link_id = self.root_node.id  # base_link

        for jnode in active_joints:
            jname = jnode.id
            final_link_id = self._follow_to_link_i(jnode)

            self._dbg(f'\n关节 {jname}:')
            self._dbg(f'  prev_link = {prev_link_id}')
            self._dbg(f'  link_i    = {final_link_id}')

            T_prev = self.urdf_links[prev_link_id]['abs_tf']
            T_curr = self.urdf_links[final_link_id]['abs_tf']

            # 在上一 DH 帧下的相对变换（q=0 时即为 DH 矩阵 A_i）
            A = inv_tf(T_prev) @ T_curr
            self._dbg(f'  A =\n{np.round(A, 6)}')

            d, theta, a, alpha = self._matrix_to_sdh(A)
            self._dbg(f'  d={d:.6f}  θ={theta:.6f}  a={a:.6f}  α={alpha:.6f}')

            robot_dh_params.append([theta, d, a, alpha])

            # 更新 DH 帧（供调试用）
            self.urdf_links[final_link_id]['abs_dh_tf'] = T_curr
            self.urdf_links[final_link_id]['dh_found']  = True

            prev_link_id = final_link_id

        return robot_dh_params

    def _dbg(self, *args):
        if self.verbose:
            print(*args)

    # ── 对外接口 ──────────────────────────────────────────────

    def get_dh_parameters(self, verbose: bool = False) -> list[list[float]]:
        """
        返回值：每行 = [theta_offset, d, a, alpha]，顺序与 DH_TABLE 一致。
        """
        self.verbose = verbose
        self.parse_urdf()
        self.calculate_tfs_in_world_frame()
        return self.calculate_dh_params()
