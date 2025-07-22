#!/usr/bin/env python3
# coding=utf-8

"""
示教模式示例
演示如何使用示教模式（无力矩状态）拖动机械臂到目标位置，并记录关节角度和末端执行器位姿。
"""

import os
import sys
import time

# 添加项目根目录到Python路径
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from alicia_duo_sdk.controller import ArmController

def format_joint_angles(angles_rad, controller):
    """格式化关节角度输出"""
    angles_deg = [angle * controller.RAD_TO_DEG for angle in angles_rad]
    
    output = []
    output.append("关节角度信息:")
    output.append("-" * 60)
    output.append("| 关节 |   弧度值   |   角度值   |")
    output.append("|------|------------|------------|")
    
    for i, (rad, deg) in enumerate(zip(angles_rad, angles_deg)):
        output.append(f"|  J{i+1}  | {rad:9.4f} | {deg:9.2f}° |")
    
    output.append("-" * 60)
    output.append(f"关节角度列表（弧度）：[{', '.join([f'{a:.4f}' for a in angles_rad])}]")
    output.append(f"关节角度列表（角度）：[{', '.join([f'{a:.2f}' for a in angles_deg])}]")
    
    return '\n'.join(output)

def format_end_effector_pose(position, quaternion, rpy):
    """格式化末端执行器位姿输出"""
    output = []
    output.append("末端执行器位姿信息:")
    output.append("-" * 60)
    
    # 位置信息
    output.append("位置 (米):")
    output.append(f"  X: {position[0]:9.6f}")
    output.append(f"  Y: {position[1]:9.6f}")
    output.append(f"  Z: {position[2]:9.6f}")
    output.append(f"  位置向量: [{position[0]:.6f}, {position[1]:.6f}, {position[2]:.6f}]")
    
    output.append("")
    
    # 姿态信息 - 四元数
    output.append("姿态 - 四元数:")
    output.append(f"  X: {quaternion[0]:9.6f}")
    output.append(f"  Y: {quaternion[1]:9.6f}")
    output.append(f"  Z: {quaternion[2]:9.6f}")
    output.append(f"  W: {quaternion[3]:9.6f}")
    output.append(f"  四元数: [{quaternion[0]:.6f}, {quaternion[1]:.6f}, {quaternion[2]:.6f}, {quaternion[3]:.6f}]")
    
    output.append("")
    
    # 姿态信息 - 欧拉角
    rpy_deg = [angle * 180.0 / 3.14159265359 for angle in rpy]
    output.append("姿态 - 欧拉角:")
    output.append(f"  Roll:  {rpy[0]:9.6f} rad ({rpy_deg[0]:9.2f}°)")
    output.append(f"  Pitch: {rpy[1]:9.6f} rad ({rpy_deg[1]:9.2f}°)")
    output.append(f"  Yaw:   {rpy[2]:9.6f} rad ({rpy_deg[2]:9.2f}°)")
    output.append(f"  RPY(弧度): [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]")
    output.append(f"  RPY(角度): [{rpy_deg[0]:.2f}, {rpy_deg[1]:.2f}, {rpy_deg[2]:.2f}]")
    
    output.append("-" * 60)
    
    return '\n'.join(output)

def main():
    """主函数"""
    print("=== 机械臂示教模式示例 ===")
    print("功能：进入示教模式，可自由拖动机械臂到目标位置")
    print("操作：按 Enter 键锁定当前位置并记录关节角度和末端执行器位姿")
    print("退出：按 Ctrl+C 退出程序")
    print("=" * 70)
    
    # 创建控制器实例
    controller = ArmController(debug_mode=False)
    
    try:
        # 连接到机械臂
        if not controller.connect():
            print("无法连接到机械臂，请检查连接")
            return
            
        print("机械臂连接成功！")
        print("\n安全提示：")
        print("- 机械臂即将进入无力矩状态，请确保安全")
        print("- 请用手支撑机械臂，防止自由下落")
        print("- 确保机械臂周围没有障碍物")
        
        # 等待用户确认
        input("\n准备好后按 Enter 键进入示教模式...")
        
        # 禁用力矩，进入示教模式
        print("\n正在进入示教模式...")
        if controller.disable_torque():
            print("✓ 已进入示教模式（无力矩状态）")
            print("现在可以自由拖动机械臂到任意位置")
        else:
            print("✗ 进入示教模式失败")
            return
        
        position_count = 1
        
        print("\n" + "=" * 70)
        print("示教模式已激活")
        print("操作说明：")
        print("- 手动拖动机械臂到目标位置")
        print("- 按 Enter 键记录当前位置和位姿")
        print("- 按 Ctrl+C 退出示教模式")
        print("=" * 70)
        
        while True:
            try:
                # 等待用户输入
                input(f"\n[位置 {position_count}] 拖动机械臂到目标位置后按 Enter 键记录...")
                
                # 暂时启用力矩以固定位置
                print("正在固定当前位置...")
                if controller.enable_torque():
                    print("✓ 位置已固定")
                    
                    # 短暂等待确保数据更新
                    time.sleep(0.2)
                    
                    # 读取当前关节角度
                    state = controller.read_joint_state()
                    joint_angles_rad = state.angles
                    
                    # 计算正向运动学，获取末端执行器位姿
                    try:
                        position_xyz, quaternion_xyzw, rpy = controller.forward_kinematics_alicia_duo(joint_angles_rad)
                        
                        print(f"\n{'='*70}")
                        print(f"位置 {position_count} 记录成功！")
                        print(f"{'='*70}")
                        
                        # 打印关节角度信息
                        print(format_joint_angles(joint_angles_rad, controller))
                        
                        print("\n")
                        
                        # 打印末端执行器位姿信息
                        print(format_end_effector_pose(position_xyz, quaternion_xyzw, rpy))
                        
                        # 提供复制粘贴格式的数据
                        print("\n便于复制的数据格式:")
                        print("-" * 40)
                        print(f"# 位置 {position_count}")
                        print(f"joint_angles = {joint_angles_rad}")
                        print(f"end_position = {position_xyz}")
                        print(f"end_quaternion = {quaternion_xyzw}")
                        print(f"end_rpy = {rpy}")
                        print("-" * 40)
                        
                    except Exception as e:
                        print(f"✗ 计算末端执行器位姿时出错: {str(e)}")
                        # 仍然显示关节角度
                        print(format_joint_angles(joint_angles_rad, controller))
                    
                    position_count += 1
                    
                    # 询问是否继续示教
                    print("\n选择操作：")
                    print("1. 继续示教（按 Enter）")
                    print("2. 退出示教模式（输入 'q' 或 'quit'）")
                    
                    choice = input("请选择: ").strip().lower()
                    
                    if choice in ['q', 'quit']:
                        print("正在退出示教模式...")
                        break
                    else:
                        # 重新进入示教模式
                        print("重新进入示教模式...")
                        if controller.disable_torque():
                            print("✓ 已重新进入示教模式")
                        else:
                            print("✗ 重新进入示教模式失败")
                            break
                else:
                    print("✗ 固定位置失败")
                    
            except KeyboardInterrupt:
                print("\n\n检测到 Ctrl+C，正在退出...")
                break
                
    except KeyboardInterrupt:
        print("\n\n程序被用户中断")
    except Exception as e:
        print(f"\n程序运行出错: {str(e)}")
    finally:
        try:
            # 确保在退出前启用力矩
            print("\n正在恢复机械臂力矩...")
            if controller.enable_torque():
                print("✓ 力矩已恢复，机械臂位置已锁定")
            else:
                print("✗ 力矩恢复失败，请手动检查机械臂状态")
        except:
            pass
            
        # 断开连接
        controller.disconnect()
        print("已断开机械臂连接")
        print(f"\n示教模式结束，共记录了 {position_count - 1} 个位置。感谢使用！")

if __name__ == "__main__":
    main()
