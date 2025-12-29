#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from cmd_upper.msg import CmdUpper
import numpy as np
import math

class ArmState:
    """用于维护单只7轴手臂状态的类"""
    def __init__(self, name, home_pose):
        self.name = name
        self.home_pose = np.array(home_pose)
        self.is_controlling = False
        self.initial_gello_pose = np.zeros(7)
        self.current_gello_pose = np.zeros(7)
        self.target_eef_pose = np.copy(self.home_pose)
        self.gripper_value = 0.0  # 0.0 (open) to 1.0 (closed)

        # 双击检测相关状态
        self.gripper_is_closed = False
        self.closure_count = 0
        self.last_closure_time = Node.get_clock(Node('dummy_node_for_clock')).now() # 初始化时间
        self.double_tap_timeout = Duration(seconds=0.5)

class GelloQposController(Node):
    def __init__(self):
        super().__init__('gello_qpos_controller')

        # 定义手臂的7轴复位姿态 [x,y,z,r,p,y,j7]
        left_home_pose = [0.3835, -1.1104, 1.9483, 2.045, -0.2473, -0.0647, 0.5]
        right_home_pose = [-0.3835, -1.1103, -1.9483, 2.045, 0.2474, -0.0648, -0.5]

        # 为左右臂创建独立的状态管理器
        self.left_arm = ArmState("left", left_home_pose)
        self.right_arm = ArmState("right", right_home_pose)

        # 创建订阅者
        self.create_subscription(
            JointState, '/left/gello/joint_states', self.gello_callback_left, 10
        )
        self.create_subscription(
            JointState, '/right/gello/joint_states', self.gello_callback_right, 10
        )

        # 创建 /cmd_upper 发布者
        self.publisher = self.create_publisher(CmdUpper, '/cmd_upper', 10)
        self.timer = self.create_timer(1.0 / 100, self.publish_command) # 100Hz 发布频率

        self.get_logger().info('Gello QPOS 7轴控制节点已启动')

    def gello_callback_left(self, msg: JointState):
        self.handle_gello_input(msg, self.left_arm)

    def gello_callback_right(self, msg: JointState):
        self.handle_gello_input(msg, self.right_arm)

    def handle_gello_input(self, msg: JointState, arm: ArmState):
        """通用处理函数，用于处理来自Gello控制器的输入"""
        # 确保消息包含7个关节 + 1个夹爪的数据
        if len(msg.position) < 8: return

        # 更新Gello姿态和夹爪数据
        arm.current_gello_pose = np.array(msg.position[:7])
        arm.gripper_value = msg.position[7] # 夹爪值在0-1之间

        # --- 夹爪双击检测逻辑 ---
        current_time = self.get_clock().now()
        is_currently_closed = arm.gripper_value < 0.5  # 夹爪闭合超过80%视为"闭合"

        # 检测从“开”到“关”的下降沿事件
        if is_currently_closed and not arm.gripper_is_closed:
            if current_time - arm.last_closure_time < arm.double_tap_timeout:
                arm.closure_count += 1
            else:
                arm.closure_count = 1  # 超时，重置计数
            
            arm.last_closure_time = current_time

            if arm.closure_count >= 2:
                arm.is_controlling = not arm.is_controlling
                self.get_logger().info(f'检测到 {arm.name} 臂夹爪双击! 控制状态: {arm.is_controlling}')
                
                if arm.is_controlling:
                    # 进入控制模式，记录初始姿态
                    arm.initial_gello_pose = np.copy(arm.current_gello_pose)
                    self.get_logger().info(f'{arm.name} 臂进入遥操作模式。')
                else:
                    # 退出控制模式，准备复位
                    self.get_logger().info(f'{arm.name} 臂退出遥操作模式，将复位。')

                arm.closure_count = 0  # 重置计数器

        arm.gripper_is_closed = is_currently_closed

        # --- 计算目标姿态 ---
        if arm.is_controlling:
            # 增量式控制：在初始姿态上应用Gello的增量变化
            pose_delta = arm.current_gello_pose - arm.initial_gello_pose
            # 注意：这里的增量映射关系需要根据实际效果进行调整（例如，乘以一个系数）
            # 当前为1:1映射
            arm.target_eef_pose = arm.home_pose + pose_delta
        else:
            # 非控制状态下，目标为复位姿态
            arm.target_eef_pose = arm.home_pose

    def publish_command(self):
        msg = CmdUpper()
        
        # --- 填充通用控制参数 ---
        msg.in_charge = 1
        msg.filt_level = 1
        msg.arm_mode = 3      
        msg.finger_mode = 3   # 假设为手指关节角控制模式
        msg.neck_mode = 8
        msg.lumbar_mode = 3
        
        # --- 填充手臂和夹爪数据 ---
        # 左臂
        msg.arx_pos_left = self.left_arm.target_eef_pose.tolist()
        msg.hand_q_left = [(1 - self.left_arm.gripper_value) * 90.0] # 0-1 -> 0-90度

        # 右臂
        msg.arx_pos_right = self.right_arm.target_eef_pose.tolist()
        msg.hand_q_right = [(1 - self.right_arm.gripper_value) * 90.0]

        # --- 填充其他默认值 ---
        msg.arm_fm_left = [0.0] * 6
        msg.arm_fm_right = [0.0] * 6
        msg.neck_q = [0.0, 0.0]
        msg.waist_q = [0.0, 0.0, 0.0]
        
        self.publisher.publish(msg)

def main():
    rclpy.init()
    node = GelloQposController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点被用户终止')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
