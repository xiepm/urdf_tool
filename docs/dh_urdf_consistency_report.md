# 严格 DH-URDF 一致性验证报告

## 概览
- Pinocchio 状态: 已通过外部解释器启用 Pinocchio：/home/xpm/miniconda3/envs/pinocchio_py/bin/python；Pinocchio=3.9.0
- 零位 FK 误差: 1.001201e+00
- 零位 Jacobian 误差: 2.000754e+00
- Pinocchio 零位 FK 误差: 1.001201e+00
- Pinocchio 零位 Jacobian 误差: 2.000044e+00

## 1. DH 模型解析
- DH 类型: `standard`
- 关节顺序: joint1, joint2, joint3, joint4, joint5, joint6, joint7
- 关节变量定义: 绕 z_{i-1} 轴旋转
- Joint 1 `joint1`: q=q1, theta_offset=0.000000, d=0.201500, a=0.000000, alpha=-1.570000
- Joint 2 `joint2`: q=q2, theta_offset=0.000000, d=0.000000, a=0.000000, alpha=1.570000
- Joint 3 `joint3`: q=q3, theta_offset=0.000000, d=0.268000, a=0.000000, alpha=1.570000
- Joint 4 `joint4`: q=q4, theta_offset=0.000000, d=0.000000, a=0.000000, alpha=-1.570000
- Joint 5 `joint5`: q=q5, theta_offset=0.000000, d=0.204000, a=0.000000, alpha=-1.570000
- Joint 6 `joint6`: q=q6, theta_offset=-1.570000, d=0.000000, a=0.088000, alpha=-1.570000
- Joint 7 `joint7`: q=q7, theta_offset=0.000000, d=0.000000, a=0.076000, alpha=0.000000

## 2. URDF 模型解析
- base_link: `base_link`
- 候选末端: end_link
- 本次使用末端: `end_link`
- 所有 link: base_link, end_link, link1, link2, link3, link4, link5, link6, link7
- `joint1` / revolute / base_link -> link1 / xyz=[0.0, 0.0, 0.2015] / rpy=[0.0, 0.0, 0.0] / axis=[0.0, 0.0, 1.0]
- `joint2` / revolute / link1 -> link2 / xyz=[0.0, 0.0, 0.0] / rpy=[-1.5708, 0.0, 0.0] / axis=[0.0, 0.0, -1.0]
- `joint3` / revolute / link2 -> link3 / xyz=[0.0, -0.268, 0.0] / rpy=[1.5708, 0.0, 0.0] / axis=[0.0, 0.0, 1.0]
- `joint4` / revolute / link3 -> link4 / xyz=[0.0, 0.0, 0.0] / rpy=[1.5708, 0.0, 0.0] / axis=[0.0, 0.0, 1.0]
- `joint5` / revolute / link4 -> link5 / xyz=[0.0, 0.204, 0.0] / rpy=[-1.5708, 0.0, 0.0] / axis=[0.0, 0.0, 1.0]
- `joint6` / revolute / link5 -> link6 / xyz=[0.0, 0.0, 0.0] / rpy=[-1.5708, 0.0, 0.0] / axis=[0.0, 0.0, 1.0]
- `joint7` / revolute / link6 -> link7 / xyz=[-0.001, -0.088, 0.0] / rpy=[-1.5708, 0.0, -1.5708] / axis=[0.0, 0.0, 1.0]
- `end_joint` / fixed / link7 -> end_link / xyz=[0.076, 0.0, 0.0] / rpy=[0.0, 0.0, 0.0] / axis=[0.0, 0.0, 0.0]

## 3. DH 与 URDF 对应关系
|物理关节|DH索引|URDF joint|URDF索引|DH旋转轴|URDF axis|正方向一致|是否反号|零位偏置(rad)|备注|
|---|---:|---|---:|---|---|---|---:|---:|---|
|joint1|1|joint1|1|z_{i-1}|[0.0, 0.0, 1.0]|是|1|1.570000|零位偏置 1.570000 rad|
|joint2|2|joint2|2|z_{i-1}|[0.0, 0.0, -1.0]|否|-1|3.140800|axis 方向与 DH 相反；零位偏置 3.140800 rad|
|joint3|3|joint3|3|z_{i-1}|[0.0, 0.0, 1.0]|是|1|0.000000|一致|
|joint4|4|joint4|4|z_{i-1}|[0.0, 0.0, 1.0]|是|1|3.140800|零位偏置 3.140800 rad|
|joint5|5|joint5|5|z_{i-1}|[0.0, 0.0, 1.0]|是|1|0.000000|一致|
|joint6|6|joint6|6|z_{i-1}|[0.0, 0.0, 1.0]|是|1|-1.570000|零位偏置 -1.570000 rad|
|joint7|7|joint7|7|z_{i-1}|[0.0, 0.0, 1.0]|是|1|-2.094399|零位偏置 -2.094399 rad|

## 4. 六项一致性检查
### 1. 关节顺序是否一致
- 结论: 需检查
- 理由: 按活动关节链顺序自动匹配 DH 与 URDF，映射矩阵 A 的列索引反映了重排关系。
- 修正量: A = [[ 1.  0.  0.  0.  0.  0.  0.]
 [ 0. -1.  0.  0.  0.  0.  0.]
 [ 0.  0.  1.  0.  0.  0.  0.]
 [ 0.  0.  0.  1.  0.  0.  0.]
 [ 0.  0.  0.  0.  1.  0.  0.]
 [ 0.  0.  0.  0.  0.  1.  0.]
 [ 0.  0.  0.  0.  0.  0.  1.]]
### 2. 每个关节正方向是否一致
- 结论: 存在反号
- 理由: 比较零位时 DH 关节轴与 URDF axis 在基坐标系下的方向夹角，若点积为负则需反号。
- 修正量: sign = [1, -1, 1, 1, 1, 1, 1]
### 3. joint axis 是否一致
- 结论: 存在轴方向风险
- 理由: URDF axis 经 joint origin 旋转并映射到基坐标系后，与 DH 理论旋转轴方向逐关节比较。
### 4. 零位是否一致
- 结论: 存在偏置
- 理由: 通过比较零位局部相对变换，提取每个关节绕 DH 轴的残余旋转，形成偏置向量 b。
- 修正量: b = [ 1.57      3.1408    0.        3.1408    0.       -1.57     -2.094399]
### 5. 基坐标系是否一致
- 结论: 通过
- 理由: 本次严格采用 `URDF link frame = DH frame`，并以所选 base_link 作为 DH 基座原点。
- 修正量: T_base = [[1. 0. 0. 0.]
 [0. 1. 0. 0.]
 [0. 0. 1. 0.]
 [0. 0. 0. 1.]]
### 6. 末端 frame 是否一致
- 结论: 存在固定末端偏差
- 理由: 比较零位末端齐次变换，若误差为固定常量则记入 tool_transform；若随姿态变化则会在 FK/Jacobian 检查中暴露。
- 修正量: T_tool = [[-2.289666e-03  2.342484e-03  9.999946e-01 -7.008943e-01]
 [-5.013798e-01  8.652215e-01 -3.174776e-03  5.021396e-02]
 [-8.652243e-01 -5.013844e-01 -8.065941e-04 -6.547121e-02]
 [ 0.000000e+00  0.000000e+00  0.000000e+00  1.000000e+00]]

## 5. 统一映射关系
```text
q_urdf = A * q_dh + b
A = [[ 1.  0.  0.  0.  0.  0.  0.]
 [ 0. -1.  0.  0.  0.  0.  0.]
 [ 0.  0.  1.  0.  0.  0.  0.]
 [ 0.  0.  0.  1.  0.  0.  0.]
 [ 0.  0.  0.  0.  1.  0.  0.]
 [ 0.  0.  0.  0.  0.  1.  0.]
 [ 0.  0.  0.  0.  0.  0.  1.]]
b = [ 1.57      3.1408    0.        3.1408    0.       -1.57     -2.094399]
tau_dh = A^T * tau_urdf
```
- 物理意义: A 描述关节顺序重排与正负号翻转，b 描述零位偏置；力矩映射使用 A^T 是为了保持虚功一致。

### Pinocchio 重力项映射样例
- 零位: tau_urdf=[ 9.1371e-17 -4.9432e-01 -1.8659e-04 -4.9014e-01  3.2775e-04  4.9381e-01
  4.2642e-04], tau_dh=[ 9.1371e-17  4.9432e-01 -1.8659e-04 -4.9014e-01  3.2775e-04  4.9381e-01
  4.2642e-04]
- 关节1 +5deg: tau_urdf=[ 9.1371e-17 -4.9432e-01 -1.8659e-04 -4.9014e-01  3.2775e-04  4.9381e-01
  4.2642e-04], tau_dh=[ 9.1371e-17  4.9432e-01 -1.8659e-04 -4.9014e-01  3.2775e-04  4.9381e-01
  4.2642e-04]

## 6. 可执行验证方案
- 单关节拨动测试：每次仅给一个 q_dh,+5°，比较 DH 与 URDF 末端位姿增量方向；若反向则检查 sign_flip。
- 多组姿态 FK 对比：测试 q=[0], q=[10°,0,...], q=[10°,-20°,15°,...]，固定偏差看 T_tool，姿态相关误差看误差是否随 q 增长。
- Jacobian 对比：在零位和两个随机姿态比较 J_dh 与 J_urdf；若存在重排/反号，应比较 A^T J_urdf 与 J_dh。
- 重力补偿方向检查：选择水平伸展、竖直上举、折叠三种姿态，对比补偿力矩符号；若某关节反向，优先检查 A 中该关节符号。

### 单关节拨动结果
- joint1: pos_err=7.057e-01, rot_err=1.640e+00, CHECK
- joint2: pos_err=7.066e-01, rot_err=1.745e+00, CHECK
- joint3: pos_err=7.057e-01, rot_err=1.690e+00, CHECK
- joint4: pos_err=7.086e-01, rot_err=1.539e+00, CHECK
- joint5: pos_err=7.057e-01, rot_err=1.640e+00, CHECK
- joint6: pos_err=7.023e-01, rot_err=1.745e+00, CHECK
- joint7: pos_err=7.057e-01, rot_err=1.640e+00, CHECK

## 7. Python 验证脚本框架
脚本结构设计：
1. 配置区：DH 类型、DH 参数表、URDF 路径、base/end、joint 映射、符号翻转、零位偏置。
2. DH FK/Jacobian：支持标准 DH 与改进 DH。
3. URDF/Pinocchio 加载：有 Pinocchio 就走 Pinocchio，否则给出提示。
4. 映射区：q_urdf = A q_dh + b。
5. 验证区：零位、单关节拨动、多姿态 FK、Jacobian、重力补偿方向。
6. 输出区：逐项打印误差与风险。

```python
import math
import numpy as np

try:
    import pinocchio as pin
except Exception:
    pin = None

DH_CONVENTION = 'standard'
URDF_PATH = '/home/xpm/projects/05_urdf/urdf/05_urdf_temp.urdf'
BASE_LINK = 'base_link'
END_FRAME = 'end_link'
JOINT_MAPPING = {
  "joint1": "joint1",
  "joint2": "joint2",
  "joint3": "joint3",
  "joint4": "joint4",
  "joint5": "joint5",
  "joint6": "joint6",
  "joint7": "joint7"
}
SIGN_FLIPS = {
  "joint1": 1,
  "joint2": -1,
  "joint3": 1,
  "joint4": 1,
  "joint5": 1,
  "joint6": 1,
  "joint7": 1
}
ZERO_OFFSETS = {
  "joint1": 1.57,
  "joint2": 3.1407999999998664,
  "joint3": 0.0,
  "joint4": 3.1408000000001466,
  "joint5": 0.0,
  "joint6": -1.5700001601274547,
  "joint7": -2.0943993438425093
}
DH_ROWS = [
  {
    "joint_name": "joint1",
    "theta_offset": 0.0,
    "d": 0.2015,
    "a": 0.0,
    "alpha": -1.57
  },
  {
    "joint_name": "joint2",
    "theta_offset": 0.0,
    "d": 0.0,
    "a": 0.0,
    "alpha": 1.57
  },
  {
    "joint_name": "joint3",
    "theta_offset": 0.0,
    "d": 0.268,
    "a": 0.0,
    "alpha": 1.57
  },
  {
    "joint_name": "joint4",
    "theta_offset": 0.0,
    "d": 0.0,
    "a": 0.0,
    "alpha": -1.57
  },
  {
    "joint_name": "joint5",
    "theta_offset": 0.0,
    "d": 0.204,
    "a": 0.0,
    "alpha": -1.57
  },
  {
    "joint_name": "joint6",
    "theta_offset": -1.57,
    "d": 0.0,
    "a": 0.088,
    "alpha": -1.57
  },
  {
    "joint_name": "joint7",
    "theta_offset": 0.0,
    "d": 0.0,
    "a": 0.076,
    "alpha": 0.0
  }
]

IDENTITY_TRANSFORM = np.eye(4, dtype=float)

def dh_transform(theta, d, a, alpha, convention):
    """
    功能：
        根据单节 DH 参数构造当前关节对应的 4x4 齐次变换矩阵。

    参数：
        theta (float): 关节角，单位为弧度。
        d (float): 连杆偏距。
        a (float): 连杆长度。
        alpha (float): 连杆扭角，单位为弧度。
        convention (str): DH 约定，支持 'standard' 和 'mdh'。

    返回值：
        np.ndarray: 4x4 齐次变换矩阵。

    处理流程：
        1. 先计算 theta 与 alpha 的三角函数；
        2. 根据标准 DH 或 MDH 的定义填充矩阵；
        3. 返回当前单节的局部变换。

    注意事项：
        - 这里返回的是单节变换，不是整条链的末端位姿；
        - 若 convention 不是 'standard'，默认按 MDH 处理。
    """
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    T = IDENTITY_TRANSFORM.copy()
    if convention == 'standard':
        # 标准 DH：Rot(z, theta) -> Trans(z, d) -> Trans(x, a) -> Rot(x, alpha)
        T[0,0] = ct; T[0,1] = -st * ca; T[0,2] = st * sa; T[0,3] = a * ct
        T[1,0] = st; T[1,1] = ct * ca; T[1,2] = -ct * sa; T[1,3] = a * st
        T[2,1] = sa; T[2,2] = ca; T[2,3] = d
        return T
    # MDH：Rot(z, theta) -> Trans(x, a) -> Rot(x, alpha) -> Trans(z, d)
    T[0,0] = ct; T[0,1] = -st; T[0,3] = a
    T[1,0] = st * ca; T[1,1] = ct * ca; T[1,2] = -sa; T[1,3] = -d * sa
    T[2,0] = st * sa; T[2,1] = ct * sa; T[2,2] = ca; T[2,3] = d * ca
    return T

def fk_dh(q_dh):
    """
    功能：
        计算整条 DH 链的末端正运动学结果。

    参数：
        q_dh (array-like): DH 关节变量数组，顺序必须与 DH_ROWS 保持一致。

    返回值：
        np.ndarray: 4x4 末端齐次变换矩阵。

    处理流程：
        1. 从单位矩阵开始累计变换；
        2. 遍历 DH 参数表逐节累乘；
        3. 输出最终末端位姿。

    注意事项：
        - q_dh 的顺序错误会直接导致末端位姿错误。
    """
    T = IDENTITY_TRANSFORM.copy()
    for i, row in enumerate(DH_ROWS):
        # 当前节实际旋转量 = theta 固定偏置 + 当前输入关节角
        theta = float(row['theta_offset']) + q_dh[i]
        T = T @ dh_transform(theta, float(row['d']), float(row['a']), float(row['alpha']), DH_CONVENTION)
    return T

def map_q(q_dh):
    """
    功能：
        把 DH 关节变量映射到 URDF / Pinocchio 所使用的关节变量。

    参数：
        q_dh (array-like): DH 定义下的关节变量数组。

    返回值：
        np.ndarray: URDF 定义下的关节变量数组。

    处理流程：
        1. 读取 DH 关节名；
        2. 找到对应的 URDF 关节名；
        3. 应用符号翻转和零位偏置；
        4. 生成 URDF 使用的关节数组。

    注意事项：
        - 这里是 DH 与 URDF 对齐的关键映射层；
        - 映射错误会让所有 FK / Jacobian 对比一起失败。
    """
    q_urdf = []
    for i, row in enumerate(DH_ROWS):
        mapped_name = JOINT_MAPPING[row['joint_name']]
        # 工程意义：把 DH 变量转换成 URDF 模型实际接收的关节驱动量。
        q_urdf.append(SIGN_FLIPS.get(mapped_name, 1.0) * q_dh[i] + ZERO_OFFSETS.get(mapped_name, 0.0))
    return np.asarray(q_urdf, dtype=float)

def fk_pinocchio(q_urdf):
    if pin is None:
        raise RuntimeError('Pinocchio 未安装')
    model = pin.buildModelFromUrdf(URDF_PATH)
    data = model.createData()
    q = np.zeros(model.nq)
    active = [name for name in model.names if name in JOINT_MAPPING.values()]
    for i, name in enumerate(active[:len(q_urdf)]):
        q[model.getJointId(name) - 1] = q_urdf[i]
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame_id = model.getFrameId(END_FRAME)
    return data.oMf[frame_id].homogeneous

def main():
    q = np.zeros(len(DH_ROWS))
    T_dh = fk_dh(q)
    print('DH FK @ zero =\n', T_dh)
    if pin is not None:
        T_urdf = fk_pinocchio(map_q(q))
        print('URDF FK @ zero =\n', T_urdf)
        print('pose error =', np.max(np.abs(T_dh - T_urdf)))
    else:
        print('Pinocchio 未安装，本脚本仅输出 DH FK 框架。')

if __name__ == '__main__':
    main()
```
