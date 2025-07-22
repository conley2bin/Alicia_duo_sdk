#!/usr/bin/env python3
# coding=utf-8

"""
Pitch角度测试脚本
用于验证不同pitch角度对应的实际夹爪姿态
"""

import os
import sys
import time
import math
import numpy as np

# 添加SDK路径
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from alicia_duo_sdk.controller import ArmController

class PitchTester:
    def __init__(self):
        self.controller = ArmController(debug_mode=False)
        
    def euler_to_rotation_matrix(self, roll, pitch, yaw):
        """将欧拉角转换为旋转矩阵"""
        # 计算各轴的旋转矩阵
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch) 
        cy, sy = math.cos(yaw), math.sin(yaw)
        
        # Z-Y-X内旋顺序的旋转矩阵
        R = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp, cp*sr, cp*cr]
        ])
        
        return R
    
    def quaternion_to_rotation_matrix(self, quat):
        """四元数转旋转矩阵"""
        x, y, z, w = quat
        
        R = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])
        
        return R

    def euler_to_quaternion(self, roll, pitch, yaw):
        """将欧拉角转换为四元数 [x, y, z, w]"""
        # 计算半角
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)

        # 计算四元数
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy

        return [qx, qy, qz, qw]
    
    def test_pitch_angles_theoretical(self):
        """理论测试：不同pitch角度对应的Z轴方向"""
        print("="*70)
        print("理论测试：不同pitch角度对应的末端Z轴方向")
        print("="*70)
        
        test_angles = [0, 30, 45, 60, 90, 120, 135, 150, 180, -30, -60, -90, -120]
        
        for pitch_deg in test_angles:
            pitch_rad = math.radians(pitch_deg)
            
            # 使用欧拉角计算旋转矩阵（roll=0, yaw=0）
            R = self.euler_to_rotation_matrix(0, pitch_rad, 0)
            
            # 初始Z轴方向 [0, 0, 1]，应用旋转
            initial_z = np.array([0, 0, 1])
            rotated_z = R @ initial_z
            
            # 分析方向
            direction_desc = self.analyze_direction(rotated_z)
            
            print(f"Pitch {pitch_deg:4d}°: Z轴方向 = [{rotated_z[0]:6.3f}, {rotated_z[1]:6.3f}, {rotated_z[2]:6.3f}] → {direction_desc}")
    
    def analyze_direction(self, vector):
        """分析向量方向的描述"""
        x, y, z = vector
        
        # 主要方向判断
        if abs(z) > 0.9:
            if z > 0:
                return "向上"
            else:
                return "向下"
        elif abs(z) < 0.1:
            if abs(x) > abs(y):
                return "水平向前" if x > 0 else "水平向后"
            else:
                return "水平向右" if y > 0 else "水平向左"
        else:
            # 斜向
            if z > 0:
                if x > 0:
                    return "斜向前上"
                else:
                    return "斜向后上"
            else:
                if x > 0:
                    return "斜向前下"
                else:
                    return "斜向后下"
    
    def test_pitch_with_ik_fk(self):
        """实际测试：通过逆运动学和正运动学验证"""
        print("\n" + "="*70)
        print("实际测试：通过IK/FK验证pitch角度")
        print("="*70)
        
        if not self.controller.connect():
            print("无法连接到机械臂，跳过实际测试")
            return
        
        # 测试位置（在工作空间内的安全位置）
        test_position = [0.25, 0.0, 0.1]
        test_yaw = 0.0  # 固定yaw为0
        test_roll = 0.0  # 固定roll为0
        
        print(f"测试位置: {test_position}")
        print(f"固定 yaw={test_yaw}°, roll={test_roll}°")
        print("-" * 70)
        
        # 测试不同的pitch角度
        test_pitches = [0, 30, 45, 60, 90, 120, 135, 150, 180, -30, -60, -90]
        
        successful_tests = []
        failed_tests = []
        
        for pitch_deg in test_pitches:
            print(f"\n测试 pitch = {pitch_deg}°")
            
            try:
                # 将欧拉角转换为四元数
                pitch_rad = math.radians(pitch_deg)
                yaw_rad = math.radians(test_yaw)
                roll_rad = math.radians(test_roll)
                
                quaternion = self.euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)
                
                # 尝试逆运动学求解
                current_angles = self.controller.read_joint_angles()
                if current_angles is None:
                    current_angles = [0.0] * 6
                
                target_angles = self.controller.inverse_kinematics_alicia_duo(
                    test_position, quaternion, current_angles
                )
                
                if target_angles is not None:
                    # 逆运动学成功，验证正运动学
                    actual_pos, actual_quat, actual_rpy = self.controller.forward_kinematics_alicia_duo(target_angles)
                    
                    # 计算实际的pitch角度
                    actual_pitch_deg = math.degrees(actual_rpy[1])
                    
                    # 计算末端Z轴方向
                    R = self.quaternion_to_rotation_matrix(actual_quat)
                    z_axis = R[:, 2]  # 第三列是Z轴方向
                    
                    direction_desc = self.analyze_direction(z_axis)
                    
                    print(f"  ✓ 逆运动学成功")
                    print(f"  目标pitch: {pitch_deg}°")
                    print(f"  实际pitch: {actual_pitch_deg:.1f}°") 
                    print(f"  Z轴方向: [{z_axis[0]:6.3f}, {z_axis[1]:6.3f}, {z_axis[2]:6.3f}] → {direction_desc}")
                    print(f"  关节角度: {[f'{math.degrees(a):.1f}' for a in target_angles]}")
                    
                    successful_tests.append({
                        'target_pitch': pitch_deg,
                        'actual_pitch': actual_pitch_deg,
                        'z_direction': z_axis,
                        'direction_desc': direction_desc,
                        'joint_angles': target_angles
                    })
                    
                else:
                    print(f"  ✗ 逆运动学求解失败")
                    failed_tests.append(pitch_deg)
                    
            except Exception as e:
                print(f"  ✗ 测试异常: {e}")
                failed_tests.append(pitch_deg)
        
        # 总结结果
        print("\n" + "="*70)
        print("测试结果总结")
        print("="*70)
        
        print(f"成功测试: {len(successful_tests)}/{len(test_pitches)}")
        print(f"失败测试: {failed_tests}")
        
        if successful_tests:
            print("\n成功的测试结果:")
            print("目标Pitch | 实际Pitch | Z轴方向描述")
            print("-" * 50)
            for test in successful_tests:
                print(f"{test['target_pitch']:8d}° | {test['actual_pitch']:8.1f}° | {test['direction_desc']}")
        
        # 寻找向下的角度
        print("\n特别关注：哪个角度对应'向下'？")
        for test in successful_tests:
            if "向下" in test['direction_desc']:
                print(f"  Pitch {test['target_pitch']}° → {test['direction_desc']}")
                print(f"    Z方向: {test['z_direction']}")
        
        self.controller.disconnect()
    
    def test_grasp_pose_logic(self):
        """测试抓取姿态逻辑"""
        print("\n" + "="*70)
        print("测试抓取姿态逻辑（模拟 move_to_grasp_pose）")
        print("="*70)
        
        if not self.controller.connect():
            print("无法连接到机械臂，跳过测试")
            return
        
        # 模拟目标物体位置
        target_position = [0.2, 0.1, 0.05]
        
        # 计算yaw角（就像代码中一样）
        yaw = math.atan2(target_position[1], target_position[0])
        yaw_deg = math.degrees(yaw)
        
        print(f"目标位置: {target_position}")
        print(f"计算得到的yaw: {yaw_deg:.1f}°")
        
        # 测试抓取代码中的pitch搜索逻辑
        print("\n搜索可行的pitch角度（从180°到-120°）:")
        print("Pitch | IK结果 | 实际姿态")
        print("-" * 40)
        
        successful_count = 0
        for pitch_deg in range(180, -120, -10):  # 步长改为-10以减少输出
            pitch_rad = math.radians(pitch_deg)
            roll = 0.0
            
            # 转换为四元数
            quaternion = self.euler_to_quaternion(roll, pitch_rad, yaw)
            
            # 尝试逆运动学
            current_angles = self.controller.read_joint_angles() or [0.0] * 6
            target_angles = self.controller.inverse_kinematics_alicia_duo(
                target_position, quaternion, current_angles
            )
            
            if target_angles is not None:
                # 验证实际姿态
                actual_pos, actual_quat, actual_rpy = self.controller.forward_kinematics_alicia_duo(target_angles)
                R = self.quaternion_to_rotation_matrix(actual_quat)
                z_axis = R[:, 2]
                direction_desc = self.analyze_direction(z_axis)
                
                print(f"{pitch_deg:5d}° |   成功   | {direction_desc}")
                successful_count += 1
                
                if successful_count == 1:  # 第一个成功的就是代码会选择的
                    print(f"      ^ 代码会选择这个角度进行抓取")
            else:
                print(f"{pitch_deg:5d}° |   失败   | -")
        
        self.controller.disconnect()
    
    def run_all_tests(self):
        """运行所有测试"""
        print("Pitch角度测试程序")
        print("用于验证不同pitch角度对应的实际夹爪姿态")
        
        # 理论测试
        self.test_pitch_angles_theoretical()
        
        # 等待用户确认
        input("\n按Enter键继续进行实际测试（需要连接机械臂）...")
        
        # 实际IK/FK测试
        self.test_pitch_with_ik_fk()
        
        # 抓取逻辑测试
        input("\n按Enter键继续测试抓取姿态逻辑...")
        self.test_grasp_pose_logic()
        
        print("\n" + "="*70)
        print("所有测试完成！")
        print("="*70)

def main():
    """主函数"""
    try:
        tester = PitchTester()
        tester.run_all_tests()
    except KeyboardInterrupt:
        print("\n\n测试被用户中断")
    except Exception as e:
        print(f"\n测试过程中发生错误: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()
