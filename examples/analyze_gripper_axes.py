#!/usr/bin/env python3
# coding=utf-8

"""
夹爪坐标系方向分析
分析夹爪坐标系各轴在底盘坐标系中的方向
"""

import os
import sys
import time
import math
import numpy as np

# 添加SDK路径
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from alicia_duo_sdk.controller import ArmController

def analyze_gripper_coordinate_system():
    """分析夹爪坐标系的方向"""
    controller = ArmController(debug_mode=False)
    
    if not controller.connect():
        print("无法连接到机械臂，将使用理论分析")
        # 使用零位姿态进行理论分析
        joint_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        pos, quat, rpy = controller.forward_kinematics_alicia_duo(joint_angles)
    else:
        print("机械臂连接成功，读取当前姿态")
        state = controller.read_joint_state()
        joint_angles = state.angles
        pos, quat, rpy = controller.forward_kinematics_alicia_duo(joint_angles)
        controller.disconnect()
    
    # 将四元数转换为旋转矩阵
    def quaternion_to_rotation_matrix(quat):
        x, y, z, w = quat
        R = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])
        return R
    
    # 获取旋转矩阵
    R = quaternion_to_rotation_matrix(quat)
    
    # 提取各轴方向向量（旋转矩阵的列向量）
    gripper_x_axis = R[:, 0]  # 夹爪X轴在底盘坐标系中的方向
    gripper_y_axis = R[:, 1]  # 夹爪Y轴在底盘坐标系中的方向  
    gripper_z_axis = R[:, 2]  # 夹爪Z轴在底盘坐标系中的方向
    
    def describe_direction(vector, axis_name):
        """描述方向向量"""
        x, y, z = vector
        
        print(f"\n{axis_name}:")
        print(f"  方向向量: [{x:8.5f}, {y:8.5f}, {z:8.5f}]")
        
        # 主要方向分析
        abs_x, abs_y, abs_z = abs(x), abs(y), abs(z)
        max_component = max(abs_x, abs_y, abs_z)
        
        if abs_z == max_component:
            if z > 0:
                main_dir = "主要朝向 +Z 方向（向上）"
            else:
                main_dir = "主要朝向 -Z 方向（向下）"
        elif abs_x == max_component:
            if x > 0:
                main_dir = "主要朝向 +X 方向（向前）"
            else:
                main_dir = "主要朝向 -X 方向（向后）"
        else:
            if y > 0:
                main_dir = "主要朝向 +Y 方向（向左）"
            else:
                main_dir = "主要朝向 -Y 方向（向右）"
        
        print(f"  {main_dir}")
        
        # 详细分量分析
        components = []
        if abs_x > 0.1:
            components.append(f"{'前' if x > 0 else '后'}({abs_x:.3f})")
        if abs_y > 0.1:
            components.append(f"{'左' if y > 0 else '右'}({abs_y:.3f})")
        if abs_z > 0.1:
            components.append(f"{'上' if z > 0 else '下'}({abs_z:.3f})")
        
        if components:
            print(f"  复合方向: {' + '.join(components)}")
    
    print("=" * 80)
    print("夹爪坐标系各轴方向分析")
    print("=" * 80)
    
    print(f"关节角度(弧度): {[f'{a:.3f}' for a in joint_angles]}")
    print(f"关节角度(度):   {[f'{math.degrees(a):.1f}' for a in joint_angles]}")
    print(f"末端位置: [{pos[0]:8.5f}, {pos[1]:8.5f}, {pos[2]:8.5f}]")
    print(f"末端姿态RPY: [{math.degrees(rpy[0]):6.1f}°, {math.degrees(rpy[1]):6.1f}°, {math.degrees(rpy[2]):6.1f}°]")
    
    # 分析各轴方向
    describe_direction(gripper_x_axis, "夹爪X轴（通常是前进方向）")
    describe_direction(gripper_y_axis, "夹爪Y轴（通常是左右方向）") 
    describe_direction(gripper_z_axis, "夹爪Z轴（通常是夹爪开合方向）")
    
    print("\n" + "=" * 80)
    print("坐标系定义说明")
    print("=" * 80)
    print("底盘坐标系:")
    print("  +X: 向前")
    print("  +Y: 向左") 
    print("  +Z: 向上")
    print("\n夹爪坐标系（一般惯例）:")
    print("  X轴: 夹爪前进方向")
    print("  Y轴: 夹爪左右方向")
    print("  Z轴: 夹爪开合方向（通常指向抓取物体的方向）")
    
    return gripper_x_axis, gripper_y_axis, gripper_z_axis

def test_different_poses():
    """测试不同姿态下夹爪坐标系的方向"""
    controller = ArmController(debug_mode=False)
    
    if not controller.connect():
        print("无法连接到机械臂，跳过姿态测试")
        return
    
    print("\n" + "=" * 80)
    print("不同姿态下的夹爪坐标系方向")
    print("=" * 80)
    
    # 测试几个典型姿态
    test_poses = [
        ("零位姿态", [0, 0, 0, 0, 0, 0]),
        ("J1旋转90°", [math.radians(90), 0, 0, 0, 0, 0]),
        ("J5旋转90°", [0, 0, 0, 0, math.radians(90), 0]),
        ("J6旋转90°", [0, 0, 0, 0, 0, math.radians(90)]),
    ]
    
    def quaternion_to_rotation_matrix(quat):
        x, y, z, w = quat
        R = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])
        return R
    
    for pose_name, joint_angles in test_poses:
        print(f"\n{pose_name}:")
        print(f"  关节角度: {[f'{math.degrees(a):6.1f}°' for a in joint_angles]}")
        
        try:
            pos, quat, rpy = controller.forward_kinematics_alicia_duo(joint_angles)
            R = quaternion_to_rotation_matrix(quat)
            
            gripper_x = R[:, 0]
            gripper_y = R[:, 1] 
            gripper_z = R[:, 2]
            
            print(f"  夹爪X轴: [{gripper_x[0]:6.3f}, {gripper_x[1]:6.3f}, {gripper_x[2]:6.3f}]")
            print(f"  夹爪Y轴: [{gripper_y[0]:6.3f}, {gripper_y[1]:6.3f}, {gripper_y[2]:6.3f}]")
            print(f"  夹爪Z轴: [{gripper_z[0]:6.3f}, {gripper_z[1]:6.3f}, {gripper_z[2]:6.3f}]")
            
        except Exception as e:
            print(f"  计算失败: {e}")
    
    controller.disconnect()

if __name__ == "__main__":
    try:
        # 分析当前或零位姿态的夹爪坐标系
        analyze_gripper_coordinate_system()
        
        # 测试不同姿态
        input("\n按Enter键测试不同姿态下的坐标系方向...")
        test_different_poses()
        
    except Exception as e:
        print(f"程序执行出错: {e}")
        import traceback
        traceback.print_exc()
