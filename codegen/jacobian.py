from sympy import symbols, sin, cos, lambdify, zeros
from sympy.matrices import Matrix, eye
from sympy.utilities.codegen import codegen
import json


class JAC_SYM:
    def __init__(self, dh_parameters, convention="mdh", tool_transform=None) -> None:
        self.num_joints = len(dh_parameters)
        self.qs = [symbols("q{}".format(i + 1)) for i in range(self.num_joints)]
        self.dh_parameters = dh_parameters
        self.convention = convention.lower()
        self.tool_transform = Matrix(tool_transform if tool_transform is not None else eye(4))
        self.jacobian = zeros(6, self.num_joints)

        self.global_tf_list = []
        self.global_tf_list.append(
            self.tf(0)
        )
        self.z_list = [self.global_tf_list[-1][:3, 2]]
        self.o_oc = []
        self.calc_jac = self.jac()

    def jac(self):
        # Use the end-effector frame origin by default. Symbolic local points make
        # the generated Jacobian code extremely large and can freeze the UI.
        local_pos = self.tool_transform[:, 3]
        last_global_tf = self.global_tf_list[-1]
        for i in range(1, self.num_joints):
            # update global tf
            global_tf = last_global_tf * self.tf(i)
            self.global_tf_list.append(global_tf)
            self.z_list.append(global_tf[:3, 2])
            last_global_tf = self.global_tf_list[-1]
        oc = self.global_tf_list[-1] * local_pos
        for i in range(self.num_joints):
            o_oc = oc - self.global_tf_list[i][:, 3]
            o_oc = o_oc[:3, :]
            self.o_oc.append(o_oc)
            self.jacobian[:3, i] = (
                self.skew_symmetric_matrix(self.z_list[i]) * self.o_oc[i]
            )
            self.jacobian[3:, i] = self.z_list[i]
        calulate_global_jacobian = lambdify(
            self.qs, self.jacobian, "numpy"
        )
        return calulate_global_jacobian

    # The followings are utility functions
    def tf(self, index):
        """
        https://en.wikipedia.org/wiki/Denavit%E2%80%93Hartenberg_parameters
        """
        dh = self.dh_parameters[index]
        theta, d, a, alpha = dh
        theta += self.qs[index]

        T = eye(4)
        if self.convention == "standard":
            T[0, 0] = cos(theta)
            T[0, 1] = -sin(theta) * cos(alpha)
            T[0, 2] = sin(theta) * sin(alpha)
            T[0, 3] = a * cos(theta)

            T[1, 0] = sin(theta)
            T[1, 1] = cos(theta) * cos(alpha)
            T[1, 2] = -cos(theta) * sin(alpha)
            T[1, 3] = a * sin(theta)

            T[2, 1] = sin(alpha)
            T[2, 2] = cos(alpha)
            T[2, 3] = d
        else:
            T[0, 0] = cos(theta)
            T[0, 1] = -sin(theta)
            T[0, 3] = a

            T[1, 0] = sin(theta) * cos(alpha)
            T[1, 1] = cos(theta) * cos(alpha)
            T[1, 2] = -sin(alpha)
            T[1, 3] = -d * sin(alpha)

            T[2, 0] = sin(theta) * sin(alpha)
            T[2, 1] = cos(theta) * sin(alpha)
            T[2, 2] = cos(alpha)
            T[2, 3] = d * cos(alpha)
        return T

    def skew_symmetric_matrix(self, vec):
        a1, a2, a3 = vec[0], vec[1], vec[2]
        return Matrix([[0, -a3, a2], [a3, 0, -a1], [-a2, a1, 0]])

    def get_extrinsic_tf(self, rpy, xyz):
        tf = eye(4)
        x_rot = self.create_from_x_rotation(rpy[0])
        y_rot = self.create_from_y_rotation(rpy[1])
        z_rot = self.create_from_z_rotation(rpy[2])
        tf[:3, :3] = z_rot * y_rot * x_rot
        tf[:3, 3] = xyz
        return tf

    def create_from_x_rotation(self, theta):
        return Matrix(
            [
                [1.0, 0.0, 0.0],
                [0.0, cos(theta), -sin(theta)],
                [0.0, sin(theta), cos(theta)],
            ]
        )

    def create_from_y_rotation(self, theta):
        return Matrix(
            [
                [cos(theta), 0.0, sin(theta)],
                [0.0, 1.0, 0.0],
                [-sin(theta), 0.0, cos(theta)],
            ]
        )

    def create_from_z_rotation(self, theta):
        return Matrix(
            [
                [cos(theta), -sin(theta), 0.0],
                [sin(theta), cos(theta), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )

    def gencpp(self):
        [(c_name, c_code), (h_name, c_header)] = codegen(("jac", self.jacobian), "c89")
        return c_code, c_header


def generate_python_jacobian(dh_parameters, convention="mdh", tool_transform=None):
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

    usage = f"""# Jacobian Usage
# Convention: {convention}
#
# This generated Python example provides:
#   - forward_kinematics(q)
#   - numerical_jacobian(q)
#
# The Jacobian is returned in 6xn form: [linear; angular].
"""

    code = f'''"""
自动生成的雅可比矩阵示例脚本。

用途：
- 基于当前 DH 参数计算末端正运动学
- 通过数值微分近似 6xn Jacobian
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
    """计算当前关节角下的末端位姿。"""
    q = np.asarray(q, dtype=float)
    T = np.eye(4, dtype=float)
    for i, (theta, d, a, alpha) in enumerate(DH_PARAMETERS):
        T = T @ dh_transform(theta + q[i], d, a, alpha)
    return T @ TOOL_TRANSFORM


def pose_error(target_T, current_T):
    """计算位姿误差，返回 `[位置误差; 旋转误差]` 形式的 6 维向量。"""
    pos_err = target_T[:3, 3] - current_T[:3, 3]
    R_err = target_T[:3, :3] @ current_T[:3, :3].T
    rot_err = 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ], dtype=float)
    return np.concatenate([pos_err, rot_err])


def numerical_jacobian(q, eps=1e-6):
    """
    使用前向差分近似计算 Jacobian。

    注意：
    - `eps` 是数值微分扰动量，过大或过小都会影响精度稳定性。
    """
    q = np.asarray(q, dtype=float)
    J = np.zeros((6, len(q)), dtype=float)
    T0 = forward_kinematics(q)
    for i in range(len(q)):
        dq = np.zeros_like(q)
        dq[i] = eps
        T1 = forward_kinematics(q + dq)
        J[:, i] = pose_error(T1, T0) / eps
    return J


if __name__ == "__main__":
    q = np.zeros(len(DH_PARAMETERS), dtype=float)
    print(numerical_jacobian(q))
'''

    return usage, code
