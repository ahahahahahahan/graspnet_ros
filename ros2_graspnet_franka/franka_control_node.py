"""Franka控制节点，接收抓取姿态并执行抓取动作"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray
import numpy as np
from ros2_graspnet_franka.coordinate_transformer import CoordinateTransformer

try:
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionIK
    from moveit_ros_planning_interface import MoveItPy
    MOVEIT_AVAILABLE = True
except ImportError:
    MOVEIT_AVAILABLE = False
    print("警告: MoveIt未安装，将使用简化的控制接口")


class FrankaControlNode(Node):
    """Franka控制ROS2节点"""
    
    def __init__(self):
        super().__init__('franka_control_node')
        
        # 参数声明
        self.declare_parameter('robot_base_frame', 'panda_link0')
        self.declare_parameter('end_effector_frame', 'panda_hand')
        self.declare_parameter('approach_distance', 0.1)
        self.declare_parameter('grasp_width', 0.04)
        self.declare_parameter('pre_grasp_width', 0.08)
        self.declare_parameter('use_moveit', True)
        
        # 获取参数
        self.robot_base_frame = self.get_parameter('robot_base_frame').get_parameter_value().string_value
        self.end_effector_frame = self.get_parameter('end_effector_frame').get_parameter_value().string_value
        self.approach_distance = self.get_parameter('approach_distance').get_parameter_value().double_value
        self.grasp_width = self.get_parameter('grasp_width').get_parameter_value().double_value
        self.pre_grasp_width = self.get_parameter('pre_grasp_width').get_parameter_value().double_value
        self.use_moveit = self.get_parameter('use_moveit').get_parameter_value().bool_value
        
        # 初始化坐标变换器
        self.coordinate_transformer = CoordinateTransformer(self)
        
        # 初始化MoveIt（如果可用）
        self.moveit = None
        if self.use_moveit and MOVEIT_AVAILABLE:
            try:
                self.moveit = MoveItPy(node_name="moveit_py_planning", 
                                      robot_description="robot_description")
                self.get_logger().info('MoveIt初始化成功')
            except Exception as e:
                self.get_logger().warn(f'MoveIt初始化失败: {str(e)}，将使用简化接口')
                self.use_moveit = False
        
        # 订阅者
        self.grasp_pose_sub = self.create_subscription(
            PoseStamped,
            '/graspnet/grasp_pose',
            self.grasp_pose_callback,
            10
        )
        
        self.grasp_info_sub = self.create_subscription(
            Float32MultiArray,
            '/graspnet/grasp_info',
            self.grasp_info_callback,
            10
        )
        
        # 状态
        self.current_grasp_pose = None
        self.current_grasp_info = None
        self.is_executing = False
        
        self.get_logger().info('Franka控制节点已启动')
    
    def grasp_pose_callback(self, msg):
        """抓取姿态回调"""
        self.current_grasp_pose = msg
        self.get_logger().info(f'收到抓取姿态: x={msg.pose.position.x:.3f}, '
                              f'y={msg.pose.position.y:.3f}, '
                              f'z={msg.pose.position.z:.3f}')
        
        if not self.is_executing:
            self.execute_grasp()
    
    def grasp_info_callback(self, msg):
        """抓取信息回调"""
        self.current_grasp_info = msg
    
    def execute_grasp(self):
        """执行抓取动作"""
        if self.current_grasp_pose is None:
            return
        
        if self.is_executing:
            self.get_logger().warn('正在执行抓取动作，忽略新请求')
            return
        
        self.is_executing = True
        
        try:
            # 坐标变换：从相机坐标系到机器人基坐标系
            pose_base = self.coordinate_transformer.transform_grasp_pose(
                self.current_grasp_pose,
                target_frame=self.robot_base_frame,
                source_frame=self.current_grasp_pose.header.frame_id
            )
            
            if pose_base is None:
                self.get_logger().error('坐标变换失败')
                self.is_executing = False
                return
            
            self.get_logger().info('开始执行抓取序列')
            
            # 执行抓取序列
            if self.use_moveit and self.moveit is not None:
                self.execute_grasp_with_moveit(pose_base)
            else:
                self.execute_grasp_simple(pose_base)
                
        except Exception as e:
            self.get_logger().error(f'执行抓取失败: {str(e)}')
            import traceback
            self.get_logger().error(traceback.format_exc())
        finally:
            self.is_executing = False
    
    def execute_grasp_with_moveit(self, pose_base):
        """使用MoveIt执行抓取"""
        try:
            planning_group = self.moveit.get_planning_component("panda_arm")
            
            # 1. 移动到预抓取位置（在抓取位置上方）
            pre_grasp_pose = self.compute_pre_grasp_pose(pose_base)
            planning_group.set_start_state_to_current_state()
            planning_group.set_goal_state_to_pose_target(
                pose_stamped_msg=pre_grasp_pose
            )
            
            plan_result = planning_group.plan()
            if plan_result:
                self.get_logger().info('预抓取路径规划成功')
                # 这里应该执行路径，实际实现需要调用MoveIt的执行接口
                # self.moveit.execute(plan_result.trajectory)
            else:
                self.get_logger().error('预抓取路径规划失败')
                return
            
            # 2. 移动到抓取位置
            planning_group.set_start_state_to_current_state()
            planning_group.set_goal_state_to_pose_target(
                pose_stamped_msg=pose_base
            )
            
            plan_result = planning_group.plan()
            if plan_result:
                self.get_logger().info('抓取路径规划成功')
                # self.moveit.execute(plan_result.trajectory)
            else:
                self.get_logger().error('抓取路径规划失败')
                return
            
            # 3. 闭合夹爪
            self.close_gripper()
            
            # 4. 抬起物体
            lift_pose = self.compute_lift_pose(pose_base)
            planning_group.set_start_state_to_current_state()
            planning_group.set_goal_state_to_pose_target(
                pose_stamped_msg=lift_pose
            )
            
            plan_result = planning_group.plan()
            if plan_result:
                self.get_logger().info('抬起路径规划成功')
                # self.moveit.execute(plan_result.trajectory)
            else:
                self.get_logger().error('抬起路径规划失败')
            
        except Exception as e:
            self.get_logger().error(f'MoveIt执行失败: {str(e)}')
    
    def execute_grasp_simple(self, pose_base):
        """简化版抓取执行（不使用MoveIt）"""
        self.get_logger().info('使用简化接口执行抓取')
        self.get_logger().info(f'目标位置: x={pose_base.pose.position.x:.3f}, '
                              f'y={pose_base.pose.position.y:.3f}, '
                              f'z={pose_base.pose.position.z:.3f}')
        
        # 这里应该调用Franka的底层控制接口
        # 例如：franka_ros2的action客户端或service客户端
        # 由于没有具体的franka_ros2接口，这里只做日志记录
        
        self.get_logger().warn('简化接口：需要实现Franka控制接口')
    
    def compute_pre_grasp_pose(self, grasp_pose):
        """计算预抓取位置（在抓取位置上方的approach_distance处）"""
        pre_grasp_pose = PoseStamped()
        pre_grasp_pose.header = grasp_pose.header
        
        # 沿z轴向上移动approach_distance
        pre_grasp_pose.pose.position.x = grasp_pose.pose.position.x
        pre_grasp_pose.pose.position.y = grasp_pose.pose.position.y
        pre_grasp_pose.pose.position.z = grasp_pose.pose.position.z + self.approach_distance
        
        pre_grasp_pose.pose.orientation = grasp_pose.pose.orientation
        
        return pre_grasp_pose
    
    def compute_lift_pose(self, grasp_pose):
        """计算抬起位置（抓取位置上方）"""
        lift_pose = PoseStamped()
        lift_pose.header = grasp_pose.header
        
        lift_pose.pose.position.x = grasp_pose.pose.position.x
        lift_pose.pose.position.y = grasp_pose.pose.position.y
        lift_pose.pose.position.z = grasp_pose.pose.position.z + 0.2
        
        lift_pose.pose.orientation = grasp_pose.pose.orientation
        
        return lift_pose
    
    def close_gripper(self):
        """闭合夹爪"""
        self.get_logger().info(f'闭合夹爪，宽度: {self.grasp_width:.3f}m')
        # 这里应该调用Franka夹爪控制接口
        # 例如：franka_gripper的action客户端
    
    def open_gripper(self):
        """打开夹爪"""
        self.get_logger().info(f'打开夹爪，宽度: {self.pre_grasp_width:.3f}m')
        # 这里应该调用Franka夹爪控制接口


def main(args=None):
    rclpy.init(args=args)
    node = FrankaControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

