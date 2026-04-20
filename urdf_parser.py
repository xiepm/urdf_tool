"""
URDF 解析与运动学辅助模块。

这个模块不直接创建 GUI，而是专注于：

- 读取 URDF 中的 link / joint / mesh 信息
- 构建树结构并识别运动链
- 为主界面和 DH 工具提供几何与运动学基础数据
"""

import numpy as np
import math
import os
from anytree import Node, RenderTree
import transformations as tf



class URDFParser:
    """
    URDF 解析器，负责把 XML 文件转换为界面和算法层都能直接使用的数据。

    职责：
    - 解析 link / joint / mesh / material / origin 信息
    - 构建机器人树结构和根到叶子的运动链
    - 生成主窗口、DH 工具和代码生成所需的数据

    核心成员：
    - `links`：按 link 名称索引的可视与碰撞信息
    - `joints`：按 URDF 顺序保存的关节信息
    - `roots`：树结构根节点列表

    使用方式：
    - 由主窗口在加载 URDF 或刷新姿态时创建
    - 也会被 DH / MDH 分析窗口复用
    """

    def __init__(self, urdf_file):
        self.urdf_file = urdf_file
        self.mesh_dir = os.path.dirname(urdf_file)
        self.links = {}
        self.joints = []
        self.parse_urdf()

    def parse_urdf(self):
        """解析 URDF 文件，提取 link、joint、visual 和 collision 信息。"""
        from xml.etree import ElementTree as ET

        urdf_data = open(self.urdf_file, "r").read()
        root = ET.fromstring(urdf_data)

        # Extract all links
        for link in root.findall("link"):
            visual = link.find("visual")
            if visual is not None:
                geometry = visual.find("geometry")
                if geometry is not None:
                    mesh = geometry.find("mesh")
                    if mesh is not None:
                        filename = mesh.get("filename")
                        # Store the mesh filename and its visual properties
                        self.links[link.get("name")] = {
                            "mesh": filename,
                            "origin": self.parse_origin(visual.find("origin")),
                            "color": self.parse_color(visual.find("material")),
                        }
                    else:
                        self.links[link.get("name")] = {
                            "mesh": None,
                        }
                else:
                    self.links[link.get("name")] = {
                            "mesh": None,
                        }
            else:
                self.links[link.get("name")] = {
                            "mesh": None,
                        }

            collision = link.find("collision")
            if collision is not None:
                geometry = collision.find("geometry")
                if geometry is not None:
                    mesh = geometry.find("mesh")
                    if link.get('name') in self.links:       
                        if mesh is not None:
                            filename = mesh.get("filename")
                            # Store the mesh filename and its visual properties
                            self.links[link.get("name")]['collision_mesh'] = filename
                            self.links[link.get("name")]['collision_origin'] = self.parse_origin(collision.find("origin"))

                        else:
                            self.links[link.get("name")]['collision_mesh'] = None
                            self.links[link.get("name")]['collision_origin'] = None
                else:
                    if link.get('name') in self.links:    
                        self.links[link.get("name")]['collision_mesh'] = None
                        self.links[link.get("name")]['collision_origin'] = None


        # Extract all joints
        for joint in root.findall("joint"):
            joint_data = {
                "name": joint.get("name"),
                "type": joint.get("type"),
                "parent": joint.find("parent").get("link"),
                "child": joint.find("child").get("link"),
                "origin": self.parse_origin(joint.find("origin")),
                "axis": self.parse_axis(joint.find("axis")),
            }
            self.joints.append(joint_data)
            
        self.roots = self.build_multiple_trees()

    def parse_origin(self, origin_element):
        """Parse origin element to get xyz and rpy"""
        if origin_element is None:
            return {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}

        xyz = list(map(float, origin_element.get("xyz", "0 0 0").split()))
        rpy = list(map(float, origin_element.get("rpy", "0 0 0").split()))
        return {"xyz": xyz, "rpy": rpy}

    def parse_color(self, material_element):
        """Parse color from material element"""
        if material_element is None:
            return [0.5, 0.5, 0.5, 1.0]  # Default gray color

        color = material_element.find("color")
        if color is not None:
            return list(map(float, color.get("rgba", "0.5 0.5 0.5 1.0").split()))
        return [0.5, 0.5, 0.5, 1.0]

    def parse_axis(self, axis_element):
        """Parse axis element"""
        if axis_element is None:
            return [0, 0, 1]
        return list(map(float, axis_element.get("xyz", "0 0 1").split()))

    def compute_transformation(self, rpy, xyz):
        """根据 `rpy + xyz` 计算 4x4 齐次变换矩阵。"""
        roll, pitch, yaw = rpy

        # Rotation matrices
        Rx = np.array(
            [
                [1, 0, 0],
                [0, math.cos(roll), -math.sin(roll)],
                [0, math.sin(roll), math.cos(roll)],
            ]
        )

        Ry = np.array(
            [
                [math.cos(pitch), 0, math.sin(pitch)],
                [0, 1, 0],
                [-math.sin(pitch), 0, math.cos(pitch)],
            ]
        )

        Rz = np.array(
            [
                [math.cos(yaw), -math.sin(yaw), 0],
                [math.sin(yaw), math.cos(yaw), 0],
                [0, 0, 1],
            ]
        )

        # Combined rotation
        R = Rz @ Ry @ Rx

        # Transformation matrix
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = xyz

        return T

    def forward_kinematics(self, qs=None):
        """
        功能：
            基于树结构和关节角计算所有 link / joint 的位姿。

        参数：
            qs (list | np.ndarray | None): 转动关节角数组，单位为弧度。

        返回值：
            dict: 以 link / joint 名为键、以 4x4 齐次变换矩阵为值的字典。

        处理流程：
            1. 找出所有树和所有链
            2. 从每棵树的根开始逐段传播变换
            3. 对 revolute 关节叠加轴向旋转
            4. 保存 joint 与 link 的世界位姿

        注意事项：
            - `qs` 的顺序必须与转动关节出现顺序一致
            - 当前主要面向开链结构，复杂闭链未特别处理
        """
        
        # Identify all chains in the URDF
        chains, trees = self.identify_chains()
        
        if len(trees) > 1:
            print('Warning: Multiple trees are found, all will be processed')
        
        # Initialize transformations dictionary
        transformations = {}
        
        # Process each tree
        for tree in trees:
            # Root link has identity transformation
            transformations[tree.name] = np.eye(4)
            
            # Find all chains in this tree
            tree_chains = [chain for chain in chains if chain["root"] == tree]
            
            # Process each chain
            for chain in tree_chains:
                # Get the nodes in the chain (alternating links and joints)
                nodes = chain["nodes"]
                
                # Traverse the chain from root to leaf
                for i in range(1, len(nodes)):
                    current_node = nodes[i]
                    parent_node = nodes[i-1]
                    
                    if current_node.node_type == "joint":
                        # Current node is a joint, parent is a link
                        joint_name = current_node.name
                        parent_link = parent_node.name
                        
                        # Find the joint data
                        joint_data = next((j for j in self.joints if j["name"] == joint_name), None)
                        
                        if joint_data:
                            # Get parent transformation
                            if parent_link in transformations:
                                T_parent = transformations[parent_link]
                            else:
                                print(f"Warning: Parent link '{parent_link}' not found in transformations")
                                T_parent = np.eye(4)
                            
                            # Compute joint transformation
                            T_joint = self.compute_transformation(
                                joint_data["origin"]["rpy"], joint_data["origin"]["xyz"]
                            )
                            
                            # If joint angles are provided and this is a revolute joint
                            if qs is not None and joint_data["type"] == "revolute":
                                # Find the index of this joint in the revolute joints list
                                rev_joints = [j for j in self.joints if j['type'] == 'revolute']
                                try:
                                    joint_index = rev_joints.index(joint_data)
                                    if joint_index < len(qs):
                                        q = qs[joint_index]
                                        # Apply rotation based on joint angle and axis
                                        joint_axis = joint_data['axis']
                                        T_update = tf.rotation_matrix(q, joint_axis)
                                        # Store joint transformation (parent * joint * rotation)
                                        transformations[joint_name] = T_parent @ T_joint @ T_update
                                    else:
                                        # Not enough joint angles provided
                                        transformations[joint_name] = T_parent @ T_joint
                                except ValueError:
                                    # Joint not found in revolute joints list
                                    transformations[joint_name] = T_parent @ T_joint
                            else:
                                # Non-revolute joint or no joint angles provided
                                transformations[joint_name] = T_parent @ T_joint
                    
                    elif current_node.node_type == "link":
                        # Current node is a link, parent is a joint
                        link_name = current_node.name
                        parent_joint = parent_node.name
                        
                        # Get parent transformation
                        if parent_joint in transformations:
                            T_parent = transformations[parent_joint]
                        else:
                            print(f"Warning: Parent joint '{parent_joint}' not found in transformations")
                            T_parent = np.eye(4)
                        
                        # Link transformation is the same as its parent joint
                        transformations[link_name] = T_parent
        
        return transformations

    def get_robot_info(self, qs=None):
        """
        功能：
            返回主界面可直接消费的机器人可视化与关节信息快照。

        参数：
            qs (list | np.ndarray | None): 当前关节角，单位为弧度。

        返回值：
            tuple: 包含 link 名、mesh 路径、变换矩阵、颜色、joint 信息等。

        处理流程：
            1. 先执行整机正运动学
            2. 把每个 link 的 visual / collision 变换组合出来
            3. 额外整理 joint 坐标系、joint axis、父子 link 关系
            4. 打包为主界面渲染和交互直接可用的数据结构

        注意事项：
            - 主界面模型刷新强依赖这个函数的返回顺序
            - visual origin 与 collision origin 都会叠加到 link 变换上
        """
        transformations = self.forward_kinematics(qs)

        link_names = []
        link_mesh_files = []
        link_mesh_transformations = []
        link_frames = []
        link_colors = []
        
        collision_mesh_files = []
        collision_mesh_transformations = []
        
        # For joint frames
        joint_names = []
        joint_frames = []
        joint_types = []
        joint_axes = []
        joint_parent_links = []
        joint_child_links = []

        # Process each link
        for name, T in transformations.items():
            link_info = self.links.get(name)
            if link_info is None:
                continue
            if link_info.get("mesh") is not None:
                # Get mesh file path
                mesh_file = link_info["mesh"]
                if not os.path.isabs(mesh_file):
                    mesh_file = os.path.join(self.mesh_dir, mesh_file)
                mesh_file = os.path.normpath(mesh_file)

                # Apply the link's visual origin transformation
                T_visual = self.compute_transformation(
                    link_info["origin"]["rpy"], link_info["origin"]["xyz"]
                )

                # Combine with the link's transformation
                T_total = T @ T_visual
                color = link_info["color"]
    
            else: # 虚拟Link
                mesh_file = None
                T_total = T
                color = None
                
            link_names.append(name)
            link_mesh_files.append(mesh_file)
            link_mesh_transformations.append(T_total)
            link_frames.append(T)
            link_colors.append(color)
                
            # Process collision
            if link_info.get("collision_mesh") is not None:
                mesh_file = link_info["collision_mesh"]
                if not os.path.isabs(mesh_file):
                    mesh_file = os.path.join(self.mesh_dir, mesh_file)
                mesh_file = os.path.normpath(mesh_file)
                
                T_collision = self.compute_transformation(
                    link_info["collision_origin"]["rpy"], link_info["collision_origin"]["xyz"]
                )

                # Combine with the link's transformation
                T_total = T @ T_collision
                collision_mesh_files.append(mesh_file)
                collision_mesh_transformations.append(T_total)

            
        # Process each joint
        for joint in self.joints:
            parent = joint["parent"]
            child = joint["child"]
            
            # Get parent transformation
            if parent in transformations:
                T_parent = transformations[parent]
            else:
                print(f"Warning: Parent link '{parent}' not found in transformations")
                T_parent = np.eye(4)
                
            # Compute joint transformation
            T_joint = self.compute_transformation(
                joint["origin"]["rpy"], joint["origin"]["xyz"]
            )
            
            # Joint frame is parent * joint
            joint_frame = T_parent @ T_joint
            
            joint_names.append(joint["name"])
            joint_frames.append(joint_frame)
            joint_types.append(joint["type"])
            joint_axes.append(joint["axis"])
            joint_parent_links.append(parent)
            joint_child_links.append(child)

        return (
            link_names,
            link_mesh_files,
            link_mesh_transformations,
            link_frames,
            link_colors,
            joint_names,
            joint_frames,
            joint_types,
            joint_axes,
            joint_parent_links,
            joint_child_links,
            collision_mesh_files,
            collision_mesh_transformations,

        )
    
    def build_multiple_trees(self):
        """Build multiple kinematic trees if the URDF contains disconnected structures"""
        # Create nodes for all links and joints first
        self.nodes = {}
        
        # Create all link nodes
        for link_name in self.links.keys():
            self.nodes[link_name] = Node(link_name, node_type="link")
            
        # Create joint nodes and establish parent-child relationships
        for joint in self.joints:
            parent_link = joint["parent"]
            child_link = joint["child"]
            joint_name = joint["name"]
            
            # Create joint node with parent being the parent link
            joint_node = Node(
                joint_name,
                parent=self.nodes[parent_link],
                node_type="joint",
                joint_type=joint["type"],
                joint_axis=joint["axis"]
            )
            self.nodes[joint_name] = joint_node
            
            # Set the child link's parent to be this joint
            self.nodes[child_link].parent = joint_node
        
        # Find all root nodes (links with no parent)
        roots = []
        for node in self.nodes.values():
            if node.is_root and node.node_type == "link":
                roots.append(node)
                
        return roots
    
    def identify_chains(self):
        """
        Identify all kinematic chains in the URDF.
        A chain is defined as a path from a root node to a leaf node.
        """
        # Build all trees
        trees = self.build_multiple_trees()
        chains = []
        
        # For each tree, find all paths from root to leaves
        for root in trees:
            # Find all leaf nodes in this tree
            leaves = [node for node in root.descendants if not node.children and node.node_type == "link"]
            
            # For each leaf, create a chain from root to leaf
            for leaf in leaves:
                chain = []
                current = leaf
                
                # Traverse up from leaf to root
                while current:
                    chain.append(current)
                    current = current.parent
                
                # Reverse to get root-to-leaf order
                chain.reverse()
                
                # Create a chain object with relevant information
                chain_info = {
                    "name": f"{root.name}_to_{leaf.name}",
                    "nodes": chain,
                    "links": [node for node in chain if node.node_type == "link"],
                    "joints": [node for node in chain if node.node_type == "joint"],
                    "root": root,
                    "leaf": leaf
                }
                
                chains.append(chain_info)
        
        return chains, trees
    
    def print_chains(self):
        """Print all kinematic chains in the URDF"""
        chains, trees = self.identify_chains()
        
        print(f"Found {len(trees)} kinematic tree(s) and {len(chains)} chain(s)")
        
        for i, tree in enumerate(trees):
            print(f"\nTree {i+1}: Root = {tree.name}")
            
            # Find chains belonging to this tree
            tree_chains = [chain for chain in chains if chain["root"] == tree]
            
            for j, chain in enumerate(tree_chains):
                print(f"  Chain {j+1}: {chain['name']}")
                print(f"    Links: {len(chain['links'])}")
                print(f"    Joints: {len(chain['joints'])}")
                print(f"    Path: ", end="")
                
                # Print the path with alternating links and joints
                for node in chain["nodes"]:
                    if node.node_type == "joint":
                        joint_type = getattr(node, "joint_type", "unknown")
                        print(f"{node.name}({joint_type}) → ", end="")
                    else:
                        if node == chain["nodes"][-1]:  # Last node
                            print(f"{node.name}", end="")
                        else:
                            print(f"{node.name} → ", end="")
                print()
    
    def get_chain_info(self):
        """
        功能：
            返回所有运动链的详细信息。

        参数：
            无。

        返回值：
            tuple:
            - list: 每条链的详细描述字典
            - list: 树根节点列表

        处理流程：
            1. 识别所有根到叶子的链
            2. 统计每条链上的 link、joint、joint axis 和 joint type
            3. 补充链上各个 link 的当前变换

        注意事项：
            - 主界面左侧“链”下拉框的数据直接来自这里
            - DH / MDH 工具也依赖这里的链结构定义
        """
        chains, trees = self.identify_chains()
        chain_info_list = []
        
        # Get transformations for all links
        transformations = self.forward_kinematics()
        
        for chain in chains:
            # Extract link and joint names in order
            link_names = [node.name for node in chain["nodes"] if node.node_type == "link"]
            joint_names = [node.name for node in chain["nodes"] if node.node_type == "joint"]
            
            # Get joint types and axes
            joint_types = []
            joint_axes = []
            
            for joint_name in joint_names:
                joint_node = self.nodes[joint_name]
                joint_types.append(getattr(joint_node, "joint_type", "unknown"))
                joint_axes.append(getattr(joint_node, "joint_axis", [0, 0, 1]))
            
            # Get link transformations
            link_transforms = []
            for link_name in link_names:
                if link_name in transformations:
                    link_transforms.append(transformations[link_name])
                else:
                    link_transforms.append(np.eye(4))
            
            # Create detailed chain info
            detailed_info = {
                "name": chain["name"],
                "root": chain["root"].name,
                "leaf": chain["leaf"].name,
                "link_names": link_names,
                "joint_names": joint_names,
                "joint_types": joint_types,
                "joint_axes": joint_axes,
                "link_transforms": link_transforms,
                "num_links": len(link_names),
                "num_joints": len(joint_names)
            }
            
            chain_info_list.append(detailed_info)
        
        return chain_info_list, trees
    
    def get_joint_axes(self, chain):
        """
        Get the axis of each joint in the chain of the URDF.
        Returns a dictionary with joint names as keys and axis vectors as values.
        """
        link_frames = chain["link_transforms"]
        joint_axes = [[0, 0, 1]] + chain["joint_axes"] # 第一个joint的axis是固定的base，默认为z向上
        joint_types = ['base'] + chain["joint_types"]
        link_names = chain["link_names"]
        
        joint_positions = []
        joint_vectors = []
        joint_xs = []
        
        for name, T, axis, joint_type in zip(link_names, link_frames, joint_axes, joint_types):

            # Extract position and orientation
            pos = T[:3, 3]
            rot = T[:3, :3]@np.array(axis)
            
            if np.allclose(np.abs(np.array(axis)), np.array([0, 0, 1])): # z axis rotation
                joint_x = T[:3, :3]@np.array([1, 0, 0])
            
            if np.allclose(np.abs(np.array(axis)), np.array([0, 1, 0])): # y axis rotation
                joint_x = T[:3, :3]@np.array([1, 0, 0])
                
            if np.allclose(np.abs(np.array(axis)), np.array([1, 0, 0])): # x axis rotation
                joint_x = T[:3, :3]@np.array([0, 1, 0])


            joint_pos = pos
            joint_vector = rot
            
            joint_positions.append(joint_pos)
            joint_vectors.append(joint_vector)
            joint_xs.append(joint_x)

        
        return joint_positions, joint_vectors, joint_xs, joint_types

    def get_chain_joint_data(self, chain):
        """按链上的顺序返回关节元数据，供 FK / IK / 位姿显示直接使用。"""
        joint_map = {joint["name"]: joint for joint in self.joints}
        joint_data = []
        for joint_name in chain["joint_names"]:
            joint = joint_map[joint_name]
            joint_data.append(
                {
                    "name": joint["name"],
                    "type": joint["type"],
                    "xyz": [float(v) for v in joint["origin"]["xyz"]],
                    "rpy": [float(v) for v in joint["origin"]["rpy"]],
                    "axis": [float(v) for v in joint["axis"]],
                }
            )
        return joint_data
    
    def calculate_mdh_origin_position(self, joint_pos, joint_vector, joint_pos_next, joint_vector_next):

        """
        计算相邻两个关节坐标系原点oi的位置
        
        参数:
            joint_pos: 第i个关节的位置 (3D向量)
            joint_vector: 第i个关节的向量 (单位向量)
            joint_pos_next: 第i+1个关节的位置 (3D向量)
            joint_vector_next: 第i+1个关节的向量 (单位向量)
        
        返回:
            oi: 坐标系原点位置 (3D向量)
            case: 情况分类 (1-4)
            common_perpendicular: 公垂线信息 (起点, 终点), 若无则为None
        """
        # 确保输入是numpy数组
        zi = np.asarray(joint_vector)
        zi_next = np.asarray(joint_vector_next)
        pi = np.asarray(joint_pos)
        pi_next = np.asarray(joint_pos_next)
        
        common_perpendicular = None
        
        # 情况1: zi和zi+1重合 (向量相同或相反)
        if np.allclose(np.cross(zi, zi_next), np.zeros(3)):
            # 两条线重合或平行
            # 检查是否在同一直线上
            diff_pos = pi_next - pi
            if np.allclose(np.cross(diff_pos, zi), np.zeros(3)):
                # 在同一直线上，返回pi作为原点
                return pi, 'coincident', None

            else:
                # 平行但不重合，进入情况3
                pass
        else:
            # 检查是否相交
            # 计算两条直线的最短距离
            cross_z = np.cross(zi, zi_next)
            diff_pos = pi_next - pi
            distance = np.abs(np.dot(diff_pos, cross_z)) / np.linalg.norm(cross_z)
            
            if np.isclose(distance, 0):
                # 情况2: 相交
                # 解方程组找到交点
                A = np.column_stack((zi, -zi_next))
                b = pi_next - pi
                t, s = np.linalg.lstsq(A, b, rcond=None)[0]
                oi = pi + t * zi
                # The common perpendicular is the intersection point itself
                common_perpendicular = (oi, oi)
                return oi, 'intersect', common_perpendicular

        
        # 情况3: 平行或情况4: 不相交也不平行
        # 计算公垂线
        
        # 向量垂直于zi和zi_next
        n = np.cross(zi, zi_next)
        
        if np.allclose(n, np.zeros(3)):
            # 情况3: 平行
            oi = pi  # 直接使用pi作为原点，即公垂线与zi的交点
            
            # 计算公垂线的两个端点
            point1 = pi
            point2 = pi_next - np.dot(pi_next - pi, zi) * zi
            common_perpendicular = (point1, point2)
            
            return oi, 'parallel', common_perpendicular

        else:
            # 情况4: 不相交也不平行 (异面直线)
            n = n / np.linalg.norm(n)
            
            # 建立方程组
            A = np.column_stack((zi, -zi_next, n))
            b = pi_next - pi
            t, s, _ = np.linalg.lstsq(A, b, rcond=None)[0]
            # 公垂线与zi的交点
            oi = pi + t * zi
            
            # 计算公垂线的两个端点
            point1 = pi + t * zi
            point2 = pi_next + s * zi_next
            common_perpendicular = (point1, point2)
            
            return oi, 'skew', common_perpendicular


    def get_mdh_frames(self, chain):
        mdh_origins, mdh_zs, mdh_xs, mdh_parameters = self.get_mdh_parameters(chain)
        
        mdh_frames = []
        
        for origin, z, x in zip(mdh_origins, mdh_zs, mdh_xs):
            y = np.cross(z, x)
            
            transform = np.eye(4)
            
            transform[:3, 3] = origin
            
            transform[:3, 0] = x
            transform[:3, 1] = y
            transform[:3, 2] = z
            
            mdh_frames.append(transform)
        
        return mdh_frames

    def update_mdh_frames(self,mdh_frames, joint_values):
        T_i_iplus1 = []
        for i, frame in enumerate(mdh_frames): #TO DO update_mdh_frame
            if i >0:
                joint = joint_values[i - 1]
                rot_z = np.eye(4)
                rot_z[0, 0] = math.cos(joint)
                rot_z[1, 0] = math.sin(joint)
                rot_z[1, 1] = math.cos(joint)
                rot_z[0, 1] = -1 * math.sin(joint)
                transform = np.linalg.inv(mdh_frames[i-1]) @ frame @ rot_z
                T_i_iplus1.append(transform)
        for i, frame in enumerate(mdh_frames):
            if i >0:
                mdh_frames[i] = mdh_frames[i - 1] @ T_i_iplus1[i - 1]
        return mdh_frames


        return 0


            
    def get_mdh_parameters(self, chain):
        """
        Get the MDH parameters of the chain under the explicit convention:
        link frame == DH/MDH frame.
        """
        link_transforms = self._get_revolute_link_frame_transforms(chain)
        mdh_origins = [tf[:3, 3].copy() for tf in link_transforms]
        mdh_zs = [self._normalize_vector(tf[:3, 2]) for tf in link_transforms]
        mdh_xs = [self._normalize_vector(tf[:3, 0]) for tf in link_transforms]

        mdh_parameters = []
        for prev_tf, curr_tf in zip(link_transforms[:-1], link_transforms[1:]):
            rel_tf = np.linalg.inv(prev_tf) @ curr_tf
            mdh_parameters.append(list(self._transform_to_mdh(rel_tf)))

        return mdh_origins, mdh_zs, mdh_xs, mdh_parameters

    def get_standard_dh_parameters(self, chain):
        """
        Get standard DH parameters for the current URDF under the explicit
        convention: link frame == DH frame.
        """
        link_transforms = self._get_revolute_link_frame_transforms(chain)
        dh_parameters = []
        for prev_tf, curr_tf in zip(link_transforms[:-1], link_transforms[1:]):
            rel_tf = np.linalg.inv(prev_tf) @ curr_tf
            dh_parameters.append(list(self._transform_to_standard_dh(rel_tf)))
        return dh_parameters

    def get_dh_frames(self, chain, convention="mdh"):
        """Return DH/MDH coordinate frames for display."""
        convention = convention.lower()
        if convention == "mdh":
            origins, zs, xs, _ = self.get_mdh_parameters(chain)
            return self._build_frame_descriptions(origins, xs, zs)

        dh_parameters = self.get_standard_dh_parameters(chain)
        return self._build_standard_dh_frames(dh_parameters)

    def get_visual_dh_frame_transforms(self, chain, joint_values=None, convention="mdh"):
        """Return 4x4 transforms for DH/MDH frames, optionally updated by joint values."""
        convention = convention.lower()
        joint_values = joint_values or []

        if convention == "mdh":
            mdh_frames = self.get_mdh_frames(chain)
            return self.update_mdh_frames(mdh_frames, joint_values)

        return self._build_standard_dh_visual_frames(chain, joint_values)

    def _build_standard_dh_visual_frames(self, chain, joint_values=None):
        dh_parameters = self.get_standard_dh_parameters(chain)
        joint_values = joint_values or []
        transforms = [np.eye(4)]
        T = np.eye(4)
        for i, (theta, d, a, alpha) in enumerate(dh_parameters):
            q = joint_values[i] if i < len(joint_values) else 0.0
            T = T @ self._dh_transform(theta + q, d, a, alpha, convention="standard")
            transforms.append(T.copy())
        return transforms

    def get_dh_calibration(self, chain, convention="mdh"):
        """Estimate a fixed post transform from DH/MDH FK to the URDF leaf frame."""
        from codegen.forward_kinematics import FK_SYM

        convention = convention.lower()
        params = self.get_mdh_parameters(chain)[3] if convention == "mdh" else self.get_standard_dh_parameters(chain)
        if not params:
            return {"consistent": False, "tool_transform": np.eye(4).tolist(), "max_error": float("inf")}

        target_link = chain["leaf"]
        fk = FK_SYM(params, convention=convention)
        sample_sets = [
            [0.0] * len(params),
            [0.2, -0.3, 0.4, -0.5, 0.2, 0.1, -0.2][:len(params)],
            [0.1, 0.2, 0.3, 0.1, -0.2, 0.4, 0.5][:len(params)],
        ]

        urdf_zero = self.forward_kinematics(sample_sets[0])[target_link]
        raw_zero = np.asarray(fk.calc_fk(*sample_sets[0]), dtype=float)
        tool_transform = np.linalg.inv(raw_zero) @ urdf_zero

        max_error = 0.0
        for qs in sample_sets:
            raw_fk = np.asarray(fk.calc_fk(*qs), dtype=float) @ tool_transform
            urdf_fk = self.forward_kinematics(qs)[target_link]
            pos_error = np.linalg.norm(raw_fk[:3, 3] - urdf_fk[:3, 3])
            rot_error = np.linalg.norm(raw_fk[:3, :3] - urdf_fk[:3, :3])
            max_error = max(max_error, pos_error + rot_error)

        return {
            "consistent": max_error < 1e-3,
            "tool_transform": tool_transform.tolist(),
            "max_error": float(max_error),
        }

    def _build_frame_descriptions(self, origins, xs, zs):
        frames = []
        for i, (origin, x_axis, z_axis) in enumerate(zip(origins, xs, zs)):
            x_axis = self._normalize_vector(x_axis)
            z_axis = self._normalize_vector(z_axis)
            y_axis = self._normalize_vector(np.cross(z_axis, x_axis))
            if np.linalg.norm(y_axis) == 0:
                y_axis = np.array([0.0, 1.0, 0.0])
            frames.append(
                {
                    "name": f"Frame {i}",
                    "origin": np.asarray(origin, dtype=float),
                    "x_axis": x_axis,
                    "y_axis": y_axis,
                    "z_axis": z_axis,
                }
            )
        return frames

    def _build_standard_dh_frames(self, dh_parameters):
        frames = []
        T = np.eye(4)
        frames.append(self._frame_from_transform("Frame 0", T))

        for i, (theta, d, a, alpha) in enumerate(dh_parameters, start=1):
            T = T @ self._dh_transform(theta, d, a, alpha, convention="standard")
            frames.append(self._frame_from_transform(f"Frame {i}", T))
        return frames

    def _get_revolute_link_frame_transforms(self, chain):
        """
        Return the base link frame plus one link frame for each revolute joint.
        This enforces the modeling rule: link frame == DH frame.
        """
        link_transforms = chain.get("link_transforms", [])
        joint_types = chain.get("joint_types", [])
        if not link_transforms:
            return [np.eye(4)]

        selected = [np.asarray(link_transforms[0], dtype=float)]
        for i, joint_type in enumerate(joint_types):
            if joint_type == "revolute" and i + 1 < len(link_transforms):
                selected.append(np.asarray(link_transforms[i + 1], dtype=float))
        return selected

    def _transform_to_standard_dh(self, transform):
        """Inverse standard DH from a homogeneous transform."""
        A = np.asarray(transform, dtype=float)
        d = float(A[2, 3])
        theta = math.atan2(float(A[1, 0]), float(A[0, 0]))
        alpha = math.atan2(float(A[2, 1]), float(A[2, 2]))

        ct = math.cos(theta)
        st = math.sin(theta)
        if abs(ct) >= abs(st):
            a = float(A[0, 3]) / ct if abs(ct) > 1e-9 else 0.0
        else:
            a = float(A[1, 3]) / st if abs(st) > 1e-9 else 0.0
        return theta, d, a, alpha

    def _transform_to_mdh(self, transform):
        """Inverse modified DH from a homogeneous transform."""
        A = np.asarray(transform, dtype=float)
        theta = math.atan2(float(-A[0, 1]), float(A[0, 0]))
        alpha = math.atan2(float(-A[1, 2]), float(A[2, 2]))
        a = float(A[0, 3])

        ca = math.cos(alpha)
        sa = math.sin(alpha)
        if abs(ca) >= abs(sa):
            d = float(A[2, 3]) / ca if abs(ca) > 1e-9 else 0.0
        else:
            d = float(-A[1, 3]) / sa if abs(sa) > 1e-9 else 0.0
        return theta, d, a, alpha

    def _frame_from_transform(self, name, transform):
        return {
            "name": name,
            "origin": np.asarray(transform[:3, 3], dtype=float),
            "x_axis": self._normalize_vector(transform[:3, 0]),
            "y_axis": self._normalize_vector(transform[:3, 1]),
            "z_axis": self._normalize_vector(transform[:3, 2]),
        }

    def _dh_transform(self, theta, d, a, alpha, convention="mdh"):
        ct = math.cos(theta)
        st = math.sin(theta)
        ca = math.cos(alpha)
        sa = math.sin(alpha)

        T = np.eye(4)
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

    def _normalize_vector(self, vec):
        arr = np.asarray(vec, dtype=float)
        norm = np.linalg.norm(arr)
        if norm == 0:
            return arr
        return arr / norm


if __name__ == "__main__":
    
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    import pybullet as p
    
    from codegen.forward_kinematics import FK_SYM
    from codegen.jacobian import JAC_SYM
    
    
    from third_parties import urdf2dh
    
    urdf_path = "descriptions/gx7/urdf/gx7_test.urdf"

    parser = URDFParser(urdf_path)
    
    parser.get_robot_info()
    parser.print_chains()

    chains, _ = parser.get_chain_info()
    
    chain = chains[0]
    
    parser.get_mdh_frames(chain)
    
    mdh_origins, mdh_zs, mdh_xs, mdh_parameters = parser.get_mdh_parameters(chain)
    
    fk = FK_SYM(mdh_parameters)

    q = [0.1] * fk.num_joints
    
    # global pos and rot
    global_pos_rot = fk.calc_fk(*q)
    print("pos=\n", global_pos_rot[:3, -1])
    print("ori=\n", global_pos_rot[:3, :3])

   

    import roboticstoolbox as rtb
    
    mdh_config = []
    for i, params in enumerate(mdh_parameters):
        theta, d, a, alpha = params
        
        mdh_config.append(rtb.RevoluteMDH(d=d, a=a, alpha=alpha, offset=theta))

    robot = rtb.DHRobot(mdh_config, name="gx7")
   
    
    T = robot.fkine(q).data[0]

    pos = T[:3, 3]
    
    ori = T[:3, :3]
    
    print('MDH RTB')
    print("pos=\n", pos)

    print("ori=\n", ori)
    
    p.connect(p.DIRECT)
    
    robot_id = p.loadURDF(urdf_path, useFixedBase=True)
    
    valid_joints = []
    for i in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, i)
        if info[2] == p.JOINT_REVOLUTE:
            valid_joints.append(i)


    for i, joint_position in zip(valid_joints, q):
        p.setJointMotorControl2(robot_id, i, p.POSITION_CONTROL, joint_position)
        
    for i in range(200):
        p.stepSimulation()
        
    link_state = p.getLinkState(robot_id, 6)
    position = link_state[4]  # Position of the link
    orientation = link_state[5]  # Orientation of the link (quaternion)

    orientation = p.getMatrixFromQuaternion(orientation)
    
    position = np.array(position)
    ori = np.array(orientation).reshape(3, 3)



    print('bullet:')
    print('pos=\n', position)
    print('ori=\n', ori)


    ##### JAC ######
    
    jac = JAC_SYM(mdh_parameters)
    
    jacobian = jac.calc_jac(*(q+[0]*3)) # the last three are local xyz offset
    print("Jacobian:\n", jacobian)
    
    rtb_jacobian = robot.jacob0(q)
    print("RTB Jacobian:\n", rtb_jacobian)
    
    bullet_jacobian = p.calculateJacobian(robot_id, 6, [0,0,0], list(q), [0]*len(q), [0]*len(q))
