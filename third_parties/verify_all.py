#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DH ↔ URDF 完整往返验证
  步骤 1: DH 参数表 → 生成 URDF
  步骤 2: URDF → 逆推 DH 参数，与原始表对比
  步骤 3: 在随机关节角下，FK_DH vs FK_URDF 数值对比
"""

import math
import sys
import numpy as np
import xml.etree.ElementTree as ET

# ── 把当前目录加入路径，让 urdf2dh 能 import helpers ──
sys.path.insert(0, '.')

# ════════════════════════════════════════════════
#  UR5 标准 DH 参数（单位 m / rad）
# ════════════════════════════════════════════════
PI = math.pi
JOINT_NAMES = [f'joint{i}' for i in range(1, 7)]

# [theta_offset, d(m), a(m), alpha(rad)]
DH_TRUTH = [
    (0.0,  0.1273,   0.0,      PI/2 ),
    (0.0,  0.0,     -0.42500,  0.0  ),
    (0.0,  0.0,     -0.39225,  0.0  ),
    (0.0,  0.10915,  0.0,      PI/2 ),
    (0.0,  0.09465,  0.0,     -PI/2 ),
    (0.0,  0.0823,   0.0,      0.0  ),
]

ATOL_DH = 1e-4   # DH 参数对比容差（m 或 rad）
ATOL_FK = 1e-6   # FK 矩阵对比容差（m）
N_RANDOM = 20

# ════════════════════════════════════════════════
#  基础变换（用于 FK_DH）
# ════════════════════════════════════════════════

def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]], float)

def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]], float)

def Tz(d):
    T = np.eye(4); T[2,3] = d; return T

def Tx(a):
    T = np.eye(4); T[0,3] = a; return T

def fk_dh(q_list, dh_table=DH_TRUTH):
    """标准 DH 正向运动学: A_i = Rz(θ_off+q)·Tz(d)·Tx(a)·Rx(α)"""
    T = np.eye(4)
    for (th_off, d, a, alpha), q in zip(dh_table, q_list):
        T = T @ Rz(th_off + q) @ Tz(d) @ Tx(a) @ Rx(alpha)
    return T

# ════════════════════════════════════════════════
#  FK via URDF（解析关节链）
# ════════════════════════════════════════════════

def _parse_vec3(s):
    return [float(x) for x in s.strip().split()]

def _Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]], float)

def rpy_mat(rpy):
    r, p, y = rpy
    return Rz(y) @ _Ry(p) @ Rx(r)

def load_urdf_chain(urdf_file):
    tree = ET.parse(urdf_file)
    root = tree.getroot()
    joints = {}
    for j in root.findall('joint'):
        name  = j.get('name')
        jtype = j.get('type')
        orig  = j.find('origin')
        xyz   = _parse_vec3(orig.get('xyz','0 0 0')) if orig is not None else [0,0,0]
        rpy   = _parse_vec3(orig.get('rpy','0 0 0')) if orig is not None else [0,0,0]
        ax_el = j.find('axis')
        axis  = _parse_vec3(ax_el.get('xyz','0 0 1')) if ax_el is not None else [0,0,1]
        ch    = j.find('child')
        pa    = j.find('parent')
        joints[name] = {
            'type': jtype, 'xyz': xyz, 'rpy': rpy, 'axis': axis,
            'child':  ch.get('link') if ch is not None else None,
            'parent': pa.get('link') if pa is not None else None,
        }

    # BFS 从 base_link 沿单链收集所有关节
    by_parent = {}
    for n, info in joints.items():
        by_parent.setdefault(info['parent'], []).append(n)

    chain, visited, cur = [], set(), 'base_link'
    while True:
        nexts = [j for j in by_parent.get(cur, []) if j not in visited]
        if not nexts:
            break
        jn = nexts[0]
        visited.add(jn)
        chain.append({**joints[jn], 'name': jn})
        cur = joints[jn]['child']
    return chain

def rodrigues(axis, q):
    """绕任意轴旋转 q 弧度的 4×4 矩阵"""
    ax = np.array(axis, float)
    ax = ax / np.linalg.norm(ax)
    ux, uy, uz = ax
    c, s = math.cos(q), math.sin(q)
    R = np.array([
        [c+ux*ux*(1-c),    ux*uy*(1-c)-uz*s, ux*uz*(1-c)+uy*s],
        [uy*ux*(1-c)+uz*s, c+uy*uy*(1-c),    uy*uz*(1-c)-ux*s],
        [uz*ux*(1-c)-uy*s, uz*uy*(1-c)+ux*s, c+uz*uz*(1-c)   ],
    ])
    T = np.eye(4); T[0:3,0:3] = R; return T

def fk_urdf(chain, q_values):
    T = np.eye(4)
    for j in chain:
        T_orig = np.eye(4)
        T_orig[0:3,0:3] = rpy_mat(j['rpy'])[0:3,0:3]
        T_orig[0:3,3]   = j['xyz']
        T = T @ T_orig
        if j['type'] == 'revolute' and j['name'] in q_values:
            T = T @ rodrigues(j['axis'], q_values[j['name']])
    return T

# ════════════════════════════════════════════════
#  辅助打印
# ════════════════════════════════════════════════

def sep(title=''):
    if title:
        print(f'\n{"─"*20} {title} {"─"*20}')
    else:
        print('─' * 60)

def result_line(label, diff, atol):
    status = '✓ PASS' if diff < atol else '✗ FAIL'
    print(f'  {label:<35} 误差: {diff:.2e}  [{status}]')
    return diff < atol

# ════════════════════════════════════════════════
#  主验证流程
# ════════════════════════════════════════════════

def main():
    URDF_FILE = 'dh_robot.urdf'

    print('=' * 60)
    print('  DH ↔ URDF 完整往返验证')
    print('=' * 60)

    # ──────────────────────────────────────────────
    # Step 1: 生成 URDF
    # ──────────────────────────────────────────────
    sep('Step 1: DH → URDF')
    import dh_to_urdf
    dh_to_urdf.main()

    # ──────────────────────────────────────────────
    # Step 2: URDF → DH，对比原始参数
    # ──────────────────────────────────────────────
    sep('Step 2: URDF → DH（逆推对比）')
    from urdf2dh import GenerateDhParams
    gen = GenerateDhParams(URDF_FILE, verbose=False)
    recovered = gen.get_dh_parameters()

    print(f'\n  {"关节":<8} {"参数":<8} {"原始值":>12} {"恢复值":>12} {"误差":>12} {"状态":>8}')
    print('  ' + '-'*56)

    param_names = ['θ_offset', 'd(m)', 'a(m)', 'α(rad)']
    all_ok_dh = True
    for i, (truth_row, rec_row) in enumerate(zip(DH_TRUTH, recovered)):
        # DH_TRUTH: [theta_offset, d, a, alpha]
        # recovered: [theta, d, a, alpha]  (theta ≈ theta_offset when q=0)
        truth_flat = [truth_row[0], truth_row[1], truth_row[2], truth_row[3]]
        rec_flat   = [rec_row[0],   rec_row[1],   rec_row[2],   rec_row[3]]
        for j, (pname, tv, rv) in enumerate(zip(param_names, truth_flat, rec_flat)):
            diff = abs(tv - rv)
            ok = diff < ATOL_DH
            if not ok:
                all_ok_dh = False
            mark = '✓' if ok else '✗'
            print(f'  joint{i+1:<3} {pname:<10} {tv:>12.6f} {rv:>12.6f} {diff:>12.2e}  {mark}')

    print()
    if all_ok_dh:
        print('  ✓ DH 参数往返一致（所有参数误差 < %.0e）' % ATOL_DH)
    else:
        print('  ✗ 存在不一致的 DH 参数，请检查')

    # ──────────────────────────────────────────────
    # Step 3: FK 数值对比
    # ──────────────────────────────────────────────
    sep('Step 3: FK 数值对比（DH vs URDF）')
    chain = load_urdf_chain(URDF_FILE)
    revolute_joints = [j['name'] for j in chain if j['type'] == 'revolute']
    print(f'  URDF 活动关节: {revolute_joints}')

    all_ok_fk = True
    worst = 0.0

    # 零位
    q0 = [0.0] * 6
    T_dh   = fk_dh(q0)
    T_urdf = fk_urdf(chain, dict(zip(JOINT_NAMES, q0)))
    d = np.max(np.abs(T_dh - T_urdf))
    worst = max(worst, d)
    ok = result_line('零位 (q=0)', d, ATOL_FK)
    all_ok_fk = all_ok_fk and ok
    print(f'    末端位置 (DH):   {T_dh[:3,3].round(4)}')
    print(f'    末端位置 (URDF): {T_urdf[:3,3].round(4)}')

    # 已知位形
    q1 = [0, -PI/2, 0, 0, 0, 0]
    T_dh   = fk_dh(q1)
    T_urdf = fk_urdf(chain, dict(zip(JOINT_NAMES, q1)))
    d = np.max(np.abs(T_dh - T_urdf))
    worst = max(worst, d)
    ok = result_line('已知位形 (j2=-π/2)', d, ATOL_FK)
    all_ok_fk = all_ok_fk and ok
    print(f'    末端位置 (DH):   {T_dh[:3,3].round(4)}')
    print(f'    末端位置 (URDF): {T_urdf[:3,3].round(4)}')

    # 随机
    rng = np.random.default_rng(42)
    print(f'\n  {N_RANDOM} 组随机关节角:')
    for i in range(N_RANDOM):
        q = rng.uniform(-PI, PI, 6).tolist()
        T_dh   = fk_dh(q)
        T_urdf = fk_urdf(chain, dict(zip(JOINT_NAMES, q)))
        d = np.max(np.abs(T_dh - T_urdf))
        worst = max(worst, d)
        if d >= ATOL_FK:
            all_ok_fk = False
            print(f'  [✗] 随机#{i+1}: 误差 {d:.2e}')

    if all_ok_fk:
        print(f'  全部通过，最大误差: {worst:.2e}')

    # ──────────────────────────────────────────────
    # 总结
    # ──────────────────────────────────────────────
    sep()
    print('验证总结:')
    print(f'  DH 参数往返:  {"✓ 通过" if all_ok_dh else "✗ 失败"}')
    print(f'  FK 数值一致:  {"✓ 通过" if all_ok_fk else "✗ 失败"}')
    overall = all_ok_dh and all_ok_fk
    print()
    if overall:
        print('✓ 全部验证通过：DH ↔ URDF 互转正确')
    else:
        print('✗ 存在问题，请查看上方详情')
    print('=' * 60)


if __name__ == '__main__':
    main()
