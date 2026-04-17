from sympy import symbols, sin, cos, lambdify
from sympy.matrices import Matrix, eye
from sympy.utilities.codegen import codegen
import json


class FK_SYM:
    def __init__(self, dh_parameters, convention="mdh", tool_transform=None) -> None:
        self.num_joints = len(dh_parameters)
        self.qs = [symbols("q{}".format(i + 1)) for i in range(self.num_joints)]
        self.dh_parameters = dh_parameters
        self.convention = convention.lower()
        self.tool_transform = Matrix(tool_transform if tool_transform is not None else eye(4))
        self.global_tf_list = []
        self.global_tf_list.append(
            self.tf(0)
        )
        self.global_pos = None
        self.calc_fk = self.fk()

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

    def fk(self):
        last_global_tf = self.global_tf_list[-1]
        for i in range(1, self.num_joints):
            self.global_tf_list.append(last_global_tf * self.tf(i))
            last_global_tf = self.global_tf_list[-1]
       
        self.global_pos_rot = self.global_tf_list[-1] * self.tool_transform
        return_global_pos_rot = lambdify(
            self.qs,
            self.global_pos_rot,
            "numpy",
        )
        return return_global_pos_rot

    # the followings are utility functions
    def get_extrinsic_tf(self, rpy, xyz):
        tf = eye(4)
        x_rot = self.create_from_x_rotation(rpy[0])
        y_rot = self.create_from_y_rotation(rpy[1])
        z_rot = self.create_from_z_rotation(rpy[2])
        tf[:3, :3] = z_rot * y_rot * x_rot
        tf[:3, 3] = xyz
        return tf

    def get_extrinsic_rot(self, rpy):
        x_rot = self.create_from_x_rotation(rpy[0])
        y_rot = self.create_from_y_rotation(rpy[1])
        z_rot = self.create_from_z_rotation(rpy[2])
        return z_rot * y_rot * x_rot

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
        [(c_name, c_code), (h_name, c_header)] = codegen(
            ("fk", self.global_pos_rot), "c89"
        )
        return c_code, c_header


def generate_python_fk(dh_parameters, convention="mdh", tool_transform=None):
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

    usage = f"""# Forward Kinematics Usage
# Convention: {convention}
#
# This generated Python example uses NumPy and matches the currently selected DH model.
# Call forward_kinematics(q) with joint angles in radians to get the 4x4 end-effector transform.
"""

    code = f"""import numpy as np

CONVENTION = {convention!r}
DH_PARAMETERS = np.array({dh_json}, dtype=float)
TOOL_TRANSFORM = np.array({tool_json}, dtype=float)


def dh_transform(theta, d, a, alpha, convention=CONVENTION):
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
    q = np.asarray(q, dtype=float)
    T = np.eye(4, dtype=float)
    for i, (theta, d, a, alpha) in enumerate(DH_PARAMETERS):
        T = T @ dh_transform(theta + q[i], d, a, alpha)
    return T @ TOOL_TRANSFORM


if __name__ == "__main__":
    q = np.zeros(len(DH_PARAMETERS), dtype=float)
    print(forward_kinematics(q))
"""

    return usage, code


    
