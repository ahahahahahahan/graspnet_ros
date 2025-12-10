"""坐标变换工具，处理相机坐标系到机器人基坐标系的转换"""

import numpy as np
import rclpy
from tf2_ros import TransformListener, Buffer
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_geometry_msgs


class CoordinateTransformer:
    """处理相机坐标系到机器人基坐标系的坐标变换"""
    
    def __init__(self, node):
        """
        Args:
            node: ROS2节点实例，用于日志记录
        """
        self.node = node
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        
    def transform_grasp_pose(self, grasp_pose_camera, target_frame='panda_link0', source_frame='camera_link'):
        """
        将抓取姿态从相机坐标系变换到机器人基坐标系
        
        Args:
            grasp_pose_camera: geometry_msgs/PoseStamped，相机坐标系下的抓取姿态
            target_frame: 目标坐标系（机器人基坐标系）
            source_frame: 源坐标系（相机坐标系）
            
        Returns:
            geometry_msgs/PoseStamped: 机器人基坐标系下的抓取姿态，如果变换失败返回None
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time()
            )
            
            pose_transformed = tf2_geometry_msgs.do_transform_pose(
                grasp_pose_camera,
                transform
            )
            
            pose_transformed.header.frame_id = target_frame
            return pose_transformed
            
        except Exception as e:
            self.node.get_logger().error(f'坐标变换失败: {str(e)}')
            return None
    
    def rotation_matrix_to_quaternion(self, rotation_matrix):
        """
        将旋转矩阵转换为四元数
        
        Args:
            rotation_matrix: numpy array (3x3) 或 (9,) 旋转矩阵
            
        Returns:
            numpy array (4,): [x, y, z, w] 四元数
        """
        if rotation_matrix.shape == (9,):
            rotation_matrix = rotation_matrix.reshape(3, 3)
        
        trace = np.trace(rotation_matrix)
        if trace > 0:
            s = np.sqrt(trace + 1.0) * 2
            w = 0.25 * s
            x = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
            y = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
            z = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
        else:
            if rotation_matrix[0, 0] > rotation_matrix[1, 1] and rotation_matrix[0, 0] > rotation_matrix[2, 2]:
                s = np.sqrt(1.0 + rotation_matrix[0, 0] - rotation_matrix[1, 1] - rotation_matrix[2, 2]) * 2
                w = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
                x = 0.25 * s
                y = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                z = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
            elif rotation_matrix[1, 1] > rotation_matrix[2, 2]:
                s = np.sqrt(1.0 + rotation_matrix[1, 1] - rotation_matrix[0, 0] - rotation_matrix[2, 2]) * 2
                w = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
                x = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                y = 0.25 * s
                z = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
            else:
                s = np.sqrt(1.0 + rotation_matrix[2, 2] - rotation_matrix[0, 0] - rotation_matrix[1, 1]) * 2
                w = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
                x = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
                y = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
                z = 0.25 * s
        
        return np.array([x, y, z, w])

