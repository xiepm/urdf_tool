import os
import re

from .sympybotics import RobotDef, RobotDynCode, robotcodegen


def create_gx7(dh_list, dh_convention="mdh"):
    dh_convention = dh_convention.lower()
    dh_list = [[str(m[3]), str(m[2]), str(m[1]), str(m[0]) + '+q'] for m in dh_list]

    rbtdef = RobotDef(
                "rbt_name",
                dh_list,
                dh_convention=dh_convention
            )

    rbtdef.frictionmodel = {'Coulomb', 'viscous', 'offset'}
    rbtdef.driveinertiamodel = 'simplified'

    rbt = RobotDynCode(rbtdef)
    rbt.calc_base_parms()

    regressor_func_str = robotcodegen.robot_code_to_func('C', rbt.H_code, 'regressor', 'H_func', rbtdef)
    
    # 使用正则表达式匹配所有 regressor[数字] 并提取数字
    numbers = re.findall(r'regressor\[(\d+)\]', regressor_func_str)
    # 将提取的字符串数字转换为整数
    numbers = [int(num) for num in numbers]
    
    NUM_BASE_REGRESSOR = max(numbers) + 1
    
    with open(os.path.join(os.path.dirname(__file__), 'usage/calc_dynamics.py'), 'r', encoding='utf-8') as f:
        calc_dynamics_usage = f.read()

    calc_dynamics_usage = calc_dynamics_usage.replace('$NUM_BASE_REGRESSOR', str(NUM_BASE_REGRESSOR))
    calc_dynamics_usage = calc_dynamics_usage.replace('$BASE_IDXS', str(rbt.dyn.base_idxs))

    return regressor_func_str, calc_dynamics_usage


def create_python_wrapper(dh_list, dh_convention="mdh"):
    c_code, python_usage = create_gx7(dh_list, dh_convention=dh_convention)
    usage = (
        "# Dynamic Base Regressor Python Wrapper\n"
        f"# Convention: {dh_convention}\n#\n"
        "# This Python helper expects the generated C/C++ regressor source to be compiled\n"
        "# into a shared library that exports H_func. Then load that library from Python.\n#\n"
        "# Workflow:\n"
        "#   1. Save the generated C/C++ source and compile it as a shared library.\n"
        "#   2. Update lib_path below to point to the compiled .so file.\n"
        "#   3. Call CalcDynamics(...).calc(q, dq, ddq).\n"
    )
    return usage, python_usage, c_code
    










