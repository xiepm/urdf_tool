import json


def generate_python_ik(dh_parameters, convention="mdh", tool_transform=None):
    """Generate a self-contained numerical IK Python example."""
    convention = convention.lower()
    dh_json = json.dumps([[float(v) for v in row] for row in dh_parameters], indent=4)
    tool_json = json.dumps(
        tool_transform if tool_transform is not None else [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        indent=4,
    )

    usage = f"""# Numerical Inverse Kinematics Usage
# Convention: {convention}
#
# This generated example uses damped least-squares and only depends on numpy.
# Fill in your target pose and optional initial guess, then run the script.
#
# Inputs:
#   target_T: 4x4 homogeneous transform of the desired end-effector pose
#   q0:       optional initial joint guess, shape (n,)
#
# Outputs:
#   q_sol:    solved joint angles in radians
#   success:  whether the solver converged
"""

    code = f'''"""
自动生成的数值逆运动学示例脚本。

用途：
- 基于当前 DH 参数计算 FK
- 使用阻尼最小二乘执行数值 IK
"""

import numpy as np

CONVENTION = {convention!r}
DH_PARAMETERS = np.array({dh_json}, dtype=float)
TOOL_TRANSFORM = np.array({tool_json}, dtype=float)


def dh_transform(theta, d, a, alpha, convention=CONVENTION):
    """根据单节 DH 参数生成局部齐次变换矩阵。"""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)

    if convention == "standard":
        return np.array([
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    return np.array([
        [ct, -st, 0.0, a],
        [st * ca, ct * ca, -sa, -d * sa],
        [st * sa, ct * sa, ca, d * ca],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def forward_kinematics(q):
    """计算当前关节角下的末端正运动学结果。"""
    T = np.eye(4, dtype=float)
    for i, (theta, d, a, alpha) in enumerate(DH_PARAMETERS):
        T = T @ dh_transform(theta + q[i], d, a, alpha)
    return T @ TOOL_TRANSFORM


def rotation_error(R_target, R_current):
    """计算两个旋转矩阵之间的小角度旋转误差向量。"""
    R_err = R_target @ R_current.T
    return 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ], dtype=float)


def pose_error(target_T, current_T):
    """组合位置误差与旋转误差，形成 IK 迭代用的 6 维误差向量。"""
    pos_err = target_T[:3, 3] - current_T[:3, 3]
    rot_err = rotation_error(target_T[:3, :3], current_T[:3, :3])
    return np.concatenate([pos_err, rot_err])


def numerical_jacobian(q, eps=1e-6):
    """使用数值微分近似求取 IK 所需 Jacobian。"""
    J = np.zeros((6, len(q)), dtype=float)
    T0 = forward_kinematics(q)
    for i in range(len(q)):
        dq = np.zeros_like(q)
        dq[i] = eps
        T1 = forward_kinematics(q + dq)
        J[:, i] = (pose_error(T1, T0)) / eps
    return J


def inverse_kinematics(target_T, q0=None, max_iters=200, tol=1e-6, damping=1e-4):
    """
    使用阻尼最小二乘法求解数值逆运动学。

    注意：
    - `q0` 初值会显著影响收敛速度和结果分支；
    - `damping` 用于改善奇异附近的数值稳定性。
    """
    q = np.zeros(len(DH_PARAMETERS), dtype=float) if q0 is None else np.array(q0, dtype=float)

    for _ in range(max_iters):
        T = forward_kinematics(q)
        err = pose_error(target_T, T)
        if np.linalg.norm(err) < tol:
            return q, True

        J = numerical_jacobian(q)
        lhs = J.T @ J + damping * np.eye(len(q))
        rhs = J.T @ err
        dq = np.linalg.solve(lhs, rhs)
        q = q + dq

        if np.linalg.norm(dq) < tol:
            return q, True

    return q, False


if __name__ == "__main__":
    target_T = np.eye(4, dtype=float)
    q_sol, success = inverse_kinematics(target_T)
    print("success =", success)
    print("q_sol =", q_sol)
    print("fk(q_sol) =\\n", forward_kinematics(q_sol))
'''

    return usage, code


def generate_cpp_ik(dh_parameters, convention="mdh", tool_transform=None):
    convention = convention.lower()
    dh_rows = ",\n        ".join(
        "{%s}" % ", ".join(f"{float(v):.16g}" for v in row) for row in dh_parameters
    )
    tool = tool_transform if tool_transform is not None else [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    tool_rows = ",\n        ".join(
        "{%s}" % ", ".join(f"{float(v):.16g}" for v in row) for row in tool
    )
    dof = len(dh_parameters)

    header = f"""#pragma once

#include <array>

namespace ik_codegen {{

constexpr int kDof = {dof};

bool inverse_kinematics(
    const std::array<double, 16>& target_T,
    std::array<double, kDof>& q,
    int max_iters = 200,
    double tol = 1e-6,
    double damping = 1e-4);

std::array<double, 16> forward_kinematics(const std::array<double, kDof>& q);
std::array<double, 6 * kDof> numerical_jacobian(const std::array<double, kDof>& q, double eps = 1e-6);

}}  // namespace ik_codegen
"""

    source = f"""#include "ik.h"

#include <array>
#include <cmath>
#include <string>

namespace ik_codegen {{

namespace {{

constexpr const char* kConvention = "{convention}";
constexpr std::array<std::array<double, 4>, kDof> kDh = {{
        {dh_rows}
}};
constexpr std::array<std::array<double, 4>, 4> kTool = {{
        {tool_rows}
}};

std::array<double, 16> identity4() {{
    return {{1, 0, 0, 0,
             0, 1, 0, 0,
             0, 0, 1, 0,
             0, 0, 0, 1}};
}}

std::array<double, 16> matmul4(const std::array<double, 16>& A, const std::array<double, 16>& B) {{
    std::array<double, 16> C{{}};
    for (int r = 0; r < 4; ++r) {{
        for (int c = 0; c < 4; ++c) {{
            double acc = 0.0;
            for (int k = 0; k < 4; ++k) {{
                acc += A[r * 4 + k] * B[k * 4 + c];
            }}
            C[r * 4 + c] = acc;
        }}
    }}
    return C;
}}

std::array<double, 16> dh_transform(double theta, double d, double a, double alpha) {{
    const double ct = std::cos(theta);
    const double st = std::sin(theta);
    const double ca = std::cos(alpha);
    const double sa = std::sin(alpha);

    if (std::string(kConvention) == "standard") {{
        return {{
            ct, -st * ca, st * sa, a * ct,
            st,  ct * ca, -ct * sa, a * st,
            0.0, sa,      ca,       d,
            0.0, 0.0,     0.0,      1.0
        }};
    }}

    return {{
        ct,      -st,      0.0, a,
        st * ca, ct * ca, -sa, -d * sa,
        st * sa, ct * sa,  ca,  d * ca,
        0.0,     0.0,      0.0, 1.0
    }};
}}

std::array<double, 6> pose_error(const std::array<double, 16>& target_T, const std::array<double, 16>& current_T) {{
    std::array<double, 6> err{{}};
    err[0] = target_T[3] - current_T[3];
    err[1] = target_T[7] - current_T[7];
    err[2] = target_T[11] - current_T[11];

    const double r00 = target_T[0] * current_T[0] + target_T[1] * current_T[1] + target_T[2] * current_T[2];
    const double r01 = target_T[0] * current_T[4] + target_T[1] * current_T[5] + target_T[2] * current_T[6];
    const double r02 = target_T[0] * current_T[8] + target_T[1] * current_T[9] + target_T[2] * current_T[10];
    const double r10 = target_T[4] * current_T[0] + target_T[5] * current_T[1] + target_T[6] * current_T[2];
    const double r11 = target_T[4] * current_T[4] + target_T[5] * current_T[5] + target_T[6] * current_T[6];
    const double r12 = target_T[4] * current_T[8] + target_T[5] * current_T[9] + target_T[6] * current_T[10];
    const double r20 = target_T[8] * current_T[0] + target_T[9] * current_T[1] + target_T[10] * current_T[2];
    const double r21 = target_T[8] * current_T[4] + target_T[9] * current_T[5] + target_T[10] * current_T[6];
    const double r22 = target_T[8] * current_T[8] + target_T[9] * current_T[9] + target_T[10] * current_T[10];
    (void)r00; (void)r01; (void)r02; (void)r10; (void)r11; (void)r12; (void)r20; (void)r21; (void)r22;

    err[3] = 0.5 * (r21 - r12);
    err[4] = 0.5 * (r02 - r20);
    err[5] = 0.5 * (r10 - r01);
    return err;
}}

}}  // namespace

std::array<double, 16> forward_kinematics(const std::array<double, kDof>& q) {{
    auto T = identity4();
    for (int i = 0; i < kDof; ++i) {{
        const auto& dh = kDh[i];
        T = matmul4(T, dh_transform(dh[0] + q[i], dh[1], dh[2], dh[3]));
    }}
    std::array<double, 16> tool{{}};
    for (int r = 0; r < 4; ++r) {{
        for (int c = 0; c < 4; ++c) {{
            tool[r * 4 + c] = kTool[r][c];
        }}
    }}
    return matmul4(T, tool);
}}

std::array<double, 6 * kDof> numerical_jacobian(const std::array<double, kDof>& q, double eps) {{
    std::array<double, 6 * kDof> J{{}};
    const auto T0 = forward_kinematics(q);
    for (int i = 0; i < kDof; ++i) {{
        auto q1 = q;
        q1[i] += eps;
        const auto T1 = forward_kinematics(q1);
        const auto err = pose_error(T1, T0);
        for (int r = 0; r < 6; ++r) {{
            J[r * kDof + i] = err[r] / eps;
        }}
    }}
    return J;
}}

bool inverse_kinematics(
    const std::array<double, 16>& target_T,
    std::array<double, kDof>& q,
    int max_iters,
    double tol,
    double damping) {{
    for (int iter = 0; iter < max_iters; ++iter) {{
        const auto T = forward_kinematics(q);
        const auto err = pose_error(target_T, T);
        double err_norm = 0.0;
        for (double v : err) err_norm += v * v;
        if (std::sqrt(err_norm) < tol) return true;

        const auto J = numerical_jacobian(q);
        std::array<double, kDof> rhs{{}};
        std::array<std::array<double, kDof>, kDof> lhs{{}};
        for (int r = 0; r < kDof; ++r) {{
            for (int c = 0; c < kDof; ++c) {{
                double acc = (r == c) ? damping : 0.0;
                for (int k = 0; k < 6; ++k) acc += J[k * kDof + r] * J[k * kDof + c];
                lhs[r][c] = acc;
            }}
            for (int k = 0; k < 6; ++k) rhs[r] += J[k * kDof + r] * err[k];
        }}

        for (int i = 0; i < kDof; ++i) {{
            double pivot = lhs[i][i];
            if (std::fabs(pivot) < 1e-12) return false;
            for (int c = i; c < kDof; ++c) lhs[i][c] /= pivot;
            rhs[i] /= pivot;
            for (int r = 0; r < kDof; ++r) {{
                if (r == i) continue;
                const double factor = lhs[r][i];
                for (int c = i; c < kDof; ++c) lhs[r][c] -= factor * lhs[i][c];
                rhs[r] -= factor * rhs[i];
            }}
        }}

        double dq_norm = 0.0;
        for (int i = 0; i < kDof; ++i) {{
            q[i] += rhs[i];
            dq_norm += rhs[i] * rhs[i];
        }}
        if (std::sqrt(dq_norm) < tol) return true;
    }}
    return false;
}}

}}  // namespace ik_codegen
"""

    return source, header
