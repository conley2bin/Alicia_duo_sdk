#!/usr/bin/env python3
# coding=utf-8

"""
重复定位精度测试示例
测试机械臂在两个位姿之间来回运动的重复定位精度。
"""

import os
import sys
import time
import math
import json
import datetime
import numpy as np
from typing import List, Tuple, Dict, Optional

# 添加项目根目录到Python路径
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from alicia_duo_sdk.controller import ArmController

class RepeatabilityTest:
    def __init__(self, controller: ArmController):
        self.controller = controller
        self.test_data = {
            'test_info': {
                'start_time': '',
                'end_time': '',
                'total_cycles': 0,
                'test_duration': 0.0
            },
            'positions': {
                'position_1': {
                    'joint_angles': [],
                    'end_effector_pose': {
                        'position': [],
                        'quaternion': [],
                        'rpy': []
                    }
                },
                'position_2': {
                    'joint_angles': [],
                    'end_effector_pose': {
                        'position': [],
                        'quaternion': [],
                        'rpy': []
                    }
                }
            },
            'movement_data': [],
            'error_analysis': {
                'position_1_errors': {
                    'position_errors': [],
                    'orientation_errors': [],
                    'max_position_error': 0.0,
                    'avg_position_error': 0.0,
                    'std_position_error': 0.0,
                    'max_orientation_error': 0.0,
                    'avg_orientation_error': 0.0,
                    'std_orientation_error': 0.0
                },
                'position_2_errors': {
                    'position_errors': [],
                    'orientation_errors': [],
                    'max_position_error': 0.0,
                    'avg_position_error': 0.0,
                    'std_position_error': 0.0,
                    'max_orientation_error': 0.0,
                    'avg_orientation_error': 0.0,
                    'std_orientation_error': 0.0
                }
            }
        }
    
    def format_pose_info(self, joint_angles: List[float], position: List[float], 
                        quaternion: List[float], rpy: List[float]) -> str:
        """格式化位姿信息输出"""
        angles_deg = [angle * self.controller.RAD_TO_DEG for angle in joint_angles]
        rpy_deg = [angle * self.controller.RAD_TO_DEG for angle in rpy]
        
        output = []
        output.append("=" * 70)
        output.append("位姿信息:")
        output.append("-" * 70)
        
        # 关节角度
        output.append("关节角度:")
        for i, (rad, deg) in enumerate(zip(joint_angles, angles_deg)):
            output.append(f"  J{i+1}: {rad:8.4f} rad ({deg:8.2f}°)")
        
        # 末端执行器位置
        output.append(f"\n末端执行器位置 (米):")
        output.append(f"  X: {position[0]:10.6f}")
        output.append(f"  Y: {position[1]:10.6f}")
        output.append(f"  Z: {position[2]:10.6f}")
        
        # 末端执行器姿态
        output.append(f"\n末端执行器姿态 - 四元数:")
        output.append(f"  X: {quaternion[0]:10.6f}")
        output.append(f"  Y: {quaternion[1]:10.6f}")
        output.append(f"  Z: {quaternion[2]:10.6f}")
        output.append(f"  W: {quaternion[3]:10.6f}")
        
        output.append(f"\n末端执行器姿态 - 欧拉角:")
        output.append(f"  Roll:  {rpy[0]:10.6f} rad ({rpy_deg[0]:8.2f}°)")
        output.append(f"  Pitch: {rpy[1]:10.6f} rad ({rpy_deg[1]:8.2f}°)")
        output.append(f"  Yaw:   {rpy[2]:10.6f} rad ({rpy_deg[2]:8.2f}°)")
        
        output.append("=" * 70)
        
        return '\n'.join(output)
    
    def calculate_position_error(self, actual_pos: List[float], 
                               target_pos: List[float]) -> float:
        """计算位置误差（欧几里得距离）"""
        return math.sqrt(sum((a - t)**2 for a, t in zip(actual_pos, target_pos)))
    
    def calculate_orientation_error(self, actual_quat: List[float], 
                                  target_quat: List[float]) -> float:
        """计算姿态误差（四元数角度差）"""
        # 计算四元数内积
        dot_product = sum(a * t for a, t in zip(actual_quat, target_quat))
        # 限制范围到[-1, 1]避免数值误差
        dot_product = max(-1.0, min(1.0, abs(dot_product)))
        # 计算角度差
        angle_error = 2.0 * math.acos(dot_product)
        return angle_error
    
    def record_teaching_position(self, position_name: str) -> bool:
        """记录示教位置"""
        print(f"\n=== 记录{position_name} ===")
        print("安全提示：")
        print("- 机械臂即将进入无力矩状态，请确保安全")
        print("- 请用手支撑机械臂，防止自由下落")
        print("- 确保机械臂周围没有障碍物")
        
        # 等待用户确认
        input(f"\n准备好后按 Enter 键进入示教模式...")
        
        # 禁用力矩，进入示教模式
        print("正在进入示教模式...")
        if not self.controller.disable_torque():
            print("✗ 进入示教模式失败")
            return False
        
        print("✓ 已进入示教模式（无力矩状态）")
        print("现在可以自由拖动机械臂到目标位置")
        
        # 等待用户确认位置
        input(f"\n拖动机械臂到{position_name}后按 Enter 键记录...")
        
        # 暂时启用力矩以固定位置
        print("正在固定当前位置...")
        if not self.controller.enable_torque():
            print("✗ 固定位置失败")
            return False
        
        print("✓ 位置已固定")
        
        # 短暂等待确保数据更新
        time.sleep(0.5)
        
        # 读取当前关节角度
        state = self.controller.read_joint_state()
        joint_angles = state.angles
        
        # 计算正向运动学
        try:
            position_xyz, quaternion_xyzw, rpy = self.controller.forward_kinematics_alicia_duo(joint_angles)
            
            # 转换为列表以便序列化
            position_list = list(position_xyz)
            quaternion_list = list(quaternion_xyzw)
            rpy_list = list(rpy)
            joint_angles_list = list(joint_angles)
            
            # 保存数据
            if position_name == "位置1":
                self.test_data['positions']['position_1']['joint_angles'] = joint_angles_list
                self.test_data['positions']['position_1']['end_effector_pose']['position'] = position_list
                self.test_data['positions']['position_1']['end_effector_pose']['quaternion'] = quaternion_list
                self.test_data['positions']['position_1']['end_effector_pose']['rpy'] = rpy_list
            else:
                self.test_data['positions']['position_2']['joint_angles'] = joint_angles_list
                self.test_data['positions']['position_2']['end_effector_pose']['position'] = position_list
                self.test_data['positions']['position_2']['end_effector_pose']['quaternion'] = quaternion_list
                self.test_data['positions']['position_2']['end_effector_pose']['rpy'] = rpy_list
            
            # 显示记录的位姿信息
            print(f"\n{position_name} 记录成功！")
            print(self.format_pose_info(joint_angles, position_list, quaternion_list, rpy_list))
            
            return True
            
        except Exception as e:
            print(f"✗ 计算末端执行器位姿时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False
    
    def move_to_position(self, target_position: List[float], 
                        target_quaternion: List[float], 
                        position_name: str,
                        initial_guess: Optional[List[float]] = None) -> Tuple[bool, List[float], List[float], List[float]]:
        """移动到指定位置"""
        print(f"正在移动到{position_name}...")
        
        # 使用逆运动学计算关节角度
        solved_angles = self.controller.inverse_kinematics_alicia_duo(
            target_position, target_quaternion, initial_guess
        )
        
        if solved_angles is None:
            print(f"✗ 逆运动学求解失败，无法移动到{position_name}")
            return False, [], [], []
        
        # 控制机械臂移动
        success = self.controller.set_joint_angles(
            solved_angles, 
            wait_for_completion=True,
            timeout=10.0,
            tolerance=0.05
        )
        
        if not success:
            print(f"✗ 移动到{position_name}失败")
            return False, [], [], []
        
        # 短暂等待确保到位
        time.sleep(0.2)
        
        # 读取实际到达的位置
        actual_state = self.controller.read_joint_state()
        actual_angles = actual_state.angles
        
        # 计算实际末端执行器位姿
        actual_position, actual_quaternion, actual_rpy = self.controller.forward_kinematics_alicia_duo(actual_angles)
        
        # 转换为列表
        actual_position_list = list(actual_position)
        actual_quaternion_list = list(actual_quaternion)
        actual_rpy_list = list(actual_rpy)
        
        return True, actual_position_list, actual_quaternion_list, actual_rpy_list
    
    def run_repeatability_test(self):
        """运行重复定位精度测试"""
        print("=== 机械臂重复定位精度测试 ===")
        print("测试流程：")
        print("1. 示教记录位置1")
        print("2. 示教记录位置2")  
        print("3. 控制机械臂在两个位置之间来回运动")
        print("4. 记录误差数据并分析")
        print("5. 导出测试报告")
        
        # 记录开始时间
        start_time = datetime.datetime.now()
        self.test_data['test_info']['start_time'] = start_time.strftime('%Y-%m-%d %H:%M:%S')
        
        try:
            # 步骤1：记录位置1
            if not self.record_teaching_position("位置1"):
                print("记录位置1失败，测试终止")
                return
            
            # 步骤2：记录位置2
            if not self.record_teaching_position("位置2"):
                print("记录位置2失败，测试终止")
                return
            
            # 获取目标位置数据
            pos1_data = self.test_data['positions']['position_1']['end_effector_pose']
            pos2_data = self.test_data['positions']['position_2']['end_effector_pose']
            
            target_pos1 = pos1_data['position']
            target_quat1 = pos1_data['quaternion']
            target_pos2 = pos2_data['position']
            target_quat2 = pos2_data['quaternion']
            
            print(f"\n=== 开始重复定位测试 ===")
            print("机械臂将在两个位置之间来回运动")
            print("按 Ctrl+C 停止测试并分析结果")
            print("-" * 50)
            
            cycle_count = 0
            current_target = 1  # 1表示位置1，2表示位置2
            
            while True:
                cycle_count += 1
                pos_error = 0.0
                ori_error = 0.0
                
                if current_target == 1:
                    # 移动到位置1
                    success, actual_pos, actual_quat, actual_rpy = self.move_to_position(
                        target_pos1, target_quat1, "位置1", 
                        self.test_data['positions']['position_1']['joint_angles']
                    )
                    
                    if success:
                        # 计算误差
                        pos_error = self.calculate_position_error(actual_pos, target_pos1)
                        ori_error = self.calculate_orientation_error(actual_quat, target_quat1)
                        
                        # 记录数据
                        self.test_data['error_analysis']['position_1_errors']['position_errors'].append(pos_error)
                        self.test_data['error_analysis']['position_1_errors']['orientation_errors'].append(ori_error)
                        
                        print(f"周期 {cycle_count} - 位置1: 位置误差={pos_error*1000:.3f}mm, 姿态误差={math.degrees(ori_error):.3f}°")
                        
                        current_target = 2
                    else:
                        print("移动到位置1失败，跳过此周期")
                        continue
                        
                else:
                    # 移动到位置2
                    success, actual_pos, actual_quat, actual_rpy = self.move_to_position(
                        target_pos2, target_quat2, "位置2",
                        self.test_data['positions']['position_2']['joint_angles']
                    )
                    
                    if success:
                        # 计算误差
                        pos_error = self.calculate_position_error(actual_pos, target_pos2)
                        ori_error = self.calculate_orientation_error(actual_quat, target_quat2)
                        
                        # 记录数据
                        self.test_data['error_analysis']['position_2_errors']['position_errors'].append(pos_error)
                        self.test_data['error_analysis']['position_2_errors']['orientation_errors'].append(ori_error)
                        
                        print(f"周期 {cycle_count} - 位置2: 位置误差={pos_error*1000:.3f}mm, 姿态误差={math.degrees(ori_error):.3f}°")
                        
                        current_target = 1
                    else:
                        print("移动到位置2失败，跳过此周期")
                        continue
                
                # 记录运动数据
                self.test_data['movement_data'].append({
                    'cycle': cycle_count,
                    'target_position': current_target,
                    'actual_position': actual_pos,
                    'actual_quaternion': actual_quat,
                    'actual_rpy': actual_rpy,
                    'position_error': pos_error,
                    'orientation_error': ori_error,
                    'timestamp': time.time()
                })
                
                # 短暂延时
                time.sleep(0.5)
                
        except KeyboardInterrupt:
            print(f"\n\n测试停止，共完成 {cycle_count} 个周期")
            self.test_data['test_info']['total_cycles'] = cycle_count
            
            # 记录结束时间
            end_time = datetime.datetime.now()
            self.test_data['test_info']['end_time'] = end_time.strftime('%Y-%m-%d %H:%M:%S')
            self.test_data['test_info']['test_duration'] = (end_time - start_time).total_seconds()
            
            # 分析误差数据
            self.analyze_errors()
            
            # 导出测试报告
            self.export_test_report()
            
        finally:
            # 回到零点
            print("\n正在将机械臂回到零点...")
            zero_angles = [0.0] * 6
            self.controller.set_joint_angles(zero_angles, wait_for_completion=True)
            print("机械臂已回到零点")
    
    def analyze_errors(self):
        """分析误差数据"""
        print("\n=== 误差分析 ===")
        
        # 分析位置1误差
        pos1_pos_errors = self.test_data['error_analysis']['position_1_errors']['position_errors']
        pos1_ori_errors = self.test_data['error_analysis']['position_1_errors']['orientation_errors']
        
        if pos1_pos_errors:
            pos1_pos_errors_mm = [e * 1000 for e in pos1_pos_errors]  # 转换为毫米
            pos1_ori_errors_deg = [math.degrees(e) for e in pos1_ori_errors]  # 转换为度
            
            self.test_data['error_analysis']['position_1_errors']['max_position_error'] = max(pos1_pos_errors_mm)
            self.test_data['error_analysis']['position_1_errors']['avg_position_error'] = float(np.mean(pos1_pos_errors_mm))
            self.test_data['error_analysis']['position_1_errors']['std_position_error'] = float(np.std(pos1_pos_errors_mm))
            
            self.test_data['error_analysis']['position_1_errors']['max_orientation_error'] = max(pos1_ori_errors_deg)
            self.test_data['error_analysis']['position_1_errors']['avg_orientation_error'] = float(np.mean(pos1_ori_errors_deg))
            self.test_data['error_analysis']['position_1_errors']['std_orientation_error'] = float(np.std(pos1_ori_errors_deg))
            
            print(f"位置1误差统计 (n={len(pos1_pos_errors)}):")
            print(f"  位置误差: 最大={max(pos1_pos_errors_mm):.3f}mm, 平均={np.mean(pos1_pos_errors_mm):.3f}mm, 标准差={np.std(pos1_pos_errors_mm):.3f}mm")
            print(f"  姿态误差: 最大={max(pos1_ori_errors_deg):.3f}°, 平均={np.mean(pos1_ori_errors_deg):.3f}°, 标准差={np.std(pos1_ori_errors_deg):.3f}°")
        
        # 分析位置2误差
        pos2_pos_errors = self.test_data['error_analysis']['position_2_errors']['position_errors']
        pos2_ori_errors = self.test_data['error_analysis']['position_2_errors']['orientation_errors']
        
        if pos2_pos_errors:
            pos2_pos_errors_mm = [e * 1000 for e in pos2_pos_errors]  # 转换为毫米
            pos2_ori_errors_deg = [math.degrees(e) for e in pos2_ori_errors]  # 转换为度
            
            self.test_data['error_analysis']['position_2_errors']['max_position_error'] = max(pos2_pos_errors_mm)
            self.test_data['error_analysis']['position_2_errors']['avg_position_error'] = float(np.mean(pos2_pos_errors_mm))
            self.test_data['error_analysis']['position_2_errors']['std_position_error'] = float(np.std(pos2_pos_errors_mm))
            
            self.test_data['error_analysis']['position_2_errors']['max_orientation_error'] = max(pos2_ori_errors_deg)
            self.test_data['error_analysis']['position_2_errors']['avg_orientation_error'] = float(np.mean(pos2_ori_errors_deg))
            self.test_data['error_analysis']['position_2_errors']['std_orientation_error'] = float(np.std(pos2_ori_errors_deg))
            
            print(f"位置2误差统计 (n={len(pos2_pos_errors)}):")
            print(f"  位置误差: 最大={max(pos2_pos_errors_mm):.3f}mm, 平均={np.mean(pos2_pos_errors_mm):.3f}mm, 标准差={np.std(pos2_pos_errors_mm):.3f}mm")
            print(f"  姿态误差: 最大={max(pos2_ori_errors_deg):.3f}°, 平均={np.mean(pos2_ori_errors_deg):.3f}°, 标准差={np.std(pos2_ori_errors_deg):.3f}°")
        
        # 整体统计
        all_pos_errors = pos1_pos_errors + pos2_pos_errors
        all_ori_errors = pos1_ori_errors + pos2_ori_errors
        
        if all_pos_errors:
            all_pos_errors_mm = [e * 1000 for e in all_pos_errors]
            all_ori_errors_deg = [math.degrees(e) for e in all_ori_errors]
            
            print(f"\n整体误差统计 (n={len(all_pos_errors)}):")
            print(f"  位置误差: 最大={max(all_pos_errors_mm):.3f}mm, 平均={np.mean(all_pos_errors_mm):.3f}mm, 标准差={np.std(all_pos_errors_mm):.3f}mm")
            print(f"  姿态误差: 最大={max(all_ori_errors_deg):.3f}°, 平均={np.mean(all_ori_errors_deg):.3f}°, 标准差={np.std(all_ori_errors_deg):.3f}°")
    
    def export_test_report(self):
        """导出测试报告"""
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        
        # 导出JSON格式的详细数据
        json_filename = f"repeatability_test_{timestamp}.json"
        with open(json_filename, 'w', encoding='utf-8') as f:
            json.dump(self.test_data, f, indent=2, ensure_ascii=False)
        
        # 导出人类可读的报告
        report_filename = f"repeatability_report_{timestamp}.txt"
        with open(report_filename, 'w', encoding='utf-8') as f:
            f.write("=== 机械臂重复定位精度测试报告 ===\n\n")
            
            # 测试信息
            f.write("测试信息:\n")
            f.write(f"  开始时间: {self.test_data['test_info']['start_time']}\n")
            f.write(f"  结束时间: {self.test_data['test_info']['end_time']}\n")
            f.write(f"  测试时长: {self.test_data['test_info']['test_duration']:.1f}秒\n")
            f.write(f"  总周期数: {self.test_data['test_info']['total_cycles']}\n\n")
            
            # 目标位置信息
            f.write("目标位置信息:\n")
            f.write("位置1:\n")
            pos1_data = self.test_data['positions']['position_1']
            f.write(f"  关节角度: {[f'{a:.4f}' for a in pos1_data['joint_angles']]}\n")
            f.write(f"  末端位置: {[f'{p:.6f}' for p in pos1_data['end_effector_pose']['position']]}\n")
            f.write(f"  末端姿态: {[f'{q:.6f}' for q in pos1_data['end_effector_pose']['quaternion']]}\n\n")
            
            f.write("位置2:\n")
            pos2_data = self.test_data['positions']['position_2']
            f.write(f"  关节角度: {[f'{a:.4f}' for a in pos2_data['joint_angles']]}\n")
            f.write(f"  末端位置: {[f'{p:.6f}' for p in pos2_data['end_effector_pose']['position']]}\n")
            f.write(f"  末端姿态: {[f'{q:.6f}' for q in pos2_data['end_effector_pose']['quaternion']]}\n\n")
            
            # 误差分析
            f.write("误差分析:\n")
            
            pos1_errors = self.test_data['error_analysis']['position_1_errors']
            if pos1_errors['position_errors']:
                f.write(f"位置1误差统计 (n={len(pos1_errors['position_errors'])}):\n")
                f.write(f"  位置误差: 最大={pos1_errors['max_position_error']:.3f}mm, ")
                f.write(f"平均={pos1_errors['avg_position_error']:.3f}mm, ")
                f.write(f"标准差={pos1_errors['std_position_error']:.3f}mm\n")
                f.write(f"  姿态误差: 最大={pos1_errors['max_orientation_error']:.3f}°, ")
                f.write(f"平均={pos1_errors['avg_orientation_error']:.3f}°, ")
                f.write(f"标准差={pos1_errors['std_orientation_error']:.3f}°\n\n")
            
            pos2_errors = self.test_data['error_analysis']['position_2_errors']
            if pos2_errors['position_errors']:
                f.write(f"位置2误差统计 (n={len(pos2_errors['position_errors'])}):\n")
                f.write(f"  位置误差: 最大={pos2_errors['max_position_error']:.3f}mm, ")
                f.write(f"平均={pos2_errors['avg_position_error']:.3f}mm, ")
                f.write(f"标准差={pos2_errors['std_position_error']:.3f}mm\n")
                f.write(f"  姿态误差: 最大={pos2_errors['max_orientation_error']:.3f}°, ")
                f.write(f"平均={pos2_errors['avg_orientation_error']:.3f}°, ")
                f.write(f"标准差={pos2_errors['std_orientation_error']:.3f}°\n\n")
        
        print(f"\n=== 测试报告已导出 ===")
        print(f"详细数据: {json_filename}")
        print(f"分析报告: {report_filename}")


def main():
    """主函数"""
    print("=== 机械臂重复定位精度测试 ===")
    
    # 创建控制器实例
    controller = ArmController(debug_mode=False)
    
    try:
        # 连接到机械臂
        if not controller.connect():
            print("无法连接到机械臂，请检查连接")
            return
        
        print("机械臂连接成功！")
        
        # 创建测试实例并运行
        test = RepeatabilityTest(controller)
        test.run_repeatability_test()
        
    except Exception as e:
        print(f"程序运行出错: {str(e)}")
        import traceback
        traceback.print_exc()
    finally:
        # 断开连接
        controller.disconnect()
        print("机械臂连接已断开")


if __name__ == "__main__":
    main()
