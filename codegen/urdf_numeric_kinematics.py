import json


def generate_python_kinematics(joint_chain, title="URDF-Calibrated Kinematics"):
    joint_chain_json = json.dumps(joint_chain, indent=4)
    dof = sum(1 for joint in joint_chain if joint["type"] == "revolute")

    usage = f"""# {title}
#
# This code is generated from the URDF chain directly and matches the visualized robot.
# It provides:
#   - forward_kinematics(q)
#   - numerical_jacobian(q)
#   - inverse_kinematics(target_T, q0=None)
#
# DOF: {dof}
"""

    code = f"""import numpy as np

JOINT_CHAIN = {joint_chain_json}


def rotation_from_rpy(rpy):
    roll, pitch, yaw = rpy
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def origin_transform(xyz, rpy):
    T = np.eye(4, dtype=float)
    T[:3, :3] = rotation_from_rpy(rpy)
    T[:3, 3] = np.array(xyz, dtype=float)
    return T


def axis_rotation(axis, theta):
    axis = np.array(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm == 0:
        return np.eye(4, dtype=float)
    axis = axis / norm
    x, y, z = axis
    c, s = np.cos(theta), np.sin(theta)
    C = 1.0 - c
    R = np.array([
        [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
    ], dtype=float)
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    return T


def forward_kinematics(q):
    q = np.array(q, dtype=float)
    T = np.eye(4, dtype=float)
    q_idx = 0
    for joint in JOINT_CHAIN:
        T = T @ origin_transform(joint["xyz"], joint["rpy"])
        if joint["type"] == "revolute":
            T = T @ axis_rotation(joint["axis"], q[q_idx])
            q_idx += 1
    return T


def rotation_error(R_target, R_current):
    R_err = R_target @ R_current.T
    return 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ], dtype=float)


def pose_error(target_T, current_T):
    pos_err = target_T[:3, 3] - current_T[:3, 3]
    rot_err = rotation_error(target_T[:3, :3], current_T[:3, :3])
    return np.concatenate([pos_err, rot_err])


def numerical_jacobian(q, eps=1e-6):
    q = np.array(q, dtype=float)
    J = np.zeros((6, len(q)), dtype=float)
    T0 = forward_kinematics(q)
    for i in range(len(q)):
        dq = np.zeros_like(q)
        dq[i] = eps
        T1 = forward_kinematics(q + dq)
        J[:, i] = pose_error(T1, T0) / eps
    return J


def inverse_kinematics(target_T, q0=None, max_iters=200, tol=1e-6, damping=1e-4):
    q = np.zeros({dof}, dtype=float) if q0 is None else np.array(q0, dtype=float)
    for _ in range(max_iters):
        T = forward_kinematics(q)
        err = pose_error(target_T, T)
        if np.linalg.norm(err) < tol:
            return q, True
        J = numerical_jacobian(q)
        dq = np.linalg.solve(J.T @ J + damping * np.eye(len(q)), J.T @ err)
        q = q + dq
        if np.linalg.norm(dq) < tol:
            return q, True
    return q, False


if __name__ == "__main__":
    q = np.zeros({dof}, dtype=float)
    T = forward_kinematics(q)
    print("FK(q=0) =\\n", T)
    print("J(q=0) =\\n", numerical_jacobian(q))
"""

    return usage, code
