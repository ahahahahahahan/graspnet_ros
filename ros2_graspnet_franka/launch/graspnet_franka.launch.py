"""启动GraspNet和Franka控制节点"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # 获取包路径
    pkg_share = FindPackageShare('ros2_graspnet_franka').find('ros2_graspnet_franka')
    
    # 默认checkpoint路径（需要用户设置）
    default_checkpoint = os.path.join(
        os.path.expanduser('~'),
        'graspnet_checkpoints',
        'checkpoint-rs.tar'
    )
    
    return LaunchDescription([
        # 参数声明
        DeclareLaunchArgument(
            'checkpoint_path',
            default_value=default_checkpoint,
            description='GraspNet模型checkpoint路径'
        ),
        DeclareLaunchArgument(
            'num_point',
            default_value='20000',
            description='点云采样点数'
        ),
        DeclareLaunchArgument(
            'num_view',
            default_value='300',
            description='视角数量'
        ),
        DeclareLaunchArgument(
            'collision_thresh',
            default_value='0.01',
            description='碰撞检测阈值'
        ),
        DeclareLaunchArgument(
            'camera_frame',
            default_value='camera_link',
            description='相机坐标系名称'
        ),
        DeclareLaunchArgument(
            'robot_base_frame',
            default_value='panda_link0',
            description='机器人基坐标系名称'
        ),
        
        # GraspNet推理节点
        Node(
            package='ros2_graspnet_franka',
            executable='graspnet_inference_node',
            name='graspnet_inference_node',
            parameters=[{
                'checkpoint_path': LaunchConfiguration('checkpoint_path'),
                'num_point': LaunchConfiguration('num_point'),
                'num_view': LaunchConfiguration('num_view'),
                'collision_thresh': LaunchConfiguration('collision_thresh'),
                'camera_frame': LaunchConfiguration('camera_frame'),
            }],
            output='screen'
        ),
        
        # Franka控制节点
        Node(
            package='ros2_graspnet_franka',
            executable='franka_control_node',
            name='franka_control_node',
            parameters=[{
                'robot_base_frame': LaunchConfiguration('robot_base_frame'),
                'approach_distance': 0.1,
                'grasp_width': 0.04,
                'pre_grasp_width': 0.08,
                'use_moveit': True,
            }],
            output='screen'
        ),
    ])

