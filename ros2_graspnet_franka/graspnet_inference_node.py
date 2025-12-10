"""GraspNet推理节点，订阅RGB-D图像并发布抓取姿态"""

import os
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray, Header
from cv_bridge import CvBridge
import torch
import open3d as o3d
from PIL import Image as PILImage

# 添加graspnet路径
# 假设ros2_graspnet_franka包与graspnet-baseline在同一工作空间
ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
# 查找graspnet根目录（向上查找）
current_dir = ROOT_DIR
while current_dir != os.path.dirname(current_dir):
    parent = os.path.dirname(current_dir)
    if os.path.exists(os.path.join(parent, 'models', 'graspnet.py')):
        GRASPNET_ROOT = parent
        break
    current_dir = parent
else:
    # 如果找不到，尝试从环境变量或默认路径
    GRASPNET_ROOT = os.path.join(os.path.expanduser('~'), 'graspnet-baseline')

sys.path.insert(0, os.path.join(GRASPNET_ROOT, 'models'))
sys.path.insert(0, os.path.join(GRASPNET_ROOT, 'utils'))

from graspnet import GraspNet, pred_decode
from collision_detector import ModelFreeCollisionDetector
from data_utils import CameraInfo as GraspNetCameraInfo, create_point_cloud_from_depth_image
from ros2_graspnet_franka.coordinate_transformer import CoordinateTransformer


class GraspNetInferenceNode(Node):
    """GraspNet推理ROS2节点"""
    
    def __init__(self):
        super().__init__('graspnet_inference_node')
        
        # 参数声明
        self.declare_parameter('checkpoint_path', '')
        self.declare_parameter('num_point', 20000)
        self.declare_parameter('num_view', 300)
        self.declare_parameter('collision_thresh', 0.01)
        self.declare_parameter('voxel_size', 0.01)
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('max_grasps', 10)
        
        # 获取参数
        checkpoint_path = self.get_parameter('checkpoint_path').get_parameter_value().string_value
        self.num_point = self.get_parameter('num_point').get_parameter_value().integer_value
        self.num_view = self.get_parameter('num_view').get_parameter_value().integer_value
        self.collision_thresh = self.get_parameter('collision_thresh').get_parameter_value().double_value
        self.voxel_size = self.get_parameter('voxel_size').get_parameter_value().double_value
        self.camera_frame = self.get_parameter('camera_frame').get_parameter_value().string_value
        self.max_grasps = self.get_parameter('max_grasps').get_parameter_value().integer_value
        
        if not checkpoint_path:
            self.get_logger().error('请设置checkpoint_path参数')
            return
        
        # 初始化模型
        self.device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        self.get_logger().info(f'使用设备: {self.device}')
        
        self.net = GraspNet(
            input_feature_dim=0,
            num_view=self.num_view,
            num_angle=12,
            num_depth=4,
            cylinder_radius=0.05,
            hmin=-0.02,
            hmax_list=[0.01, 0.02, 0.03, 0.04],
            is_training=False
        )
        self.net.to(self.device)
        
        checkpoint = torch.load(checkpoint_path, map_location=self.device)
        self.net.load_state_dict(checkpoint['model_state_dict'])
        self.net.eval()
        self.get_logger().info(f'模型加载成功: {checkpoint_path}')
        
        # 初始化工具
        self.bridge = CvBridge()
        self.coordinate_transformer = CoordinateTransformer(self)
        
        # 存储相机内参
        self.camera_info = None
        self.camera_info_received = False
        
        # 订阅者
        self.color_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.color_callback,
            10
        )
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_callback,
            10
        )
        
        # 发布者
        self.grasp_pose_pub = self.create_publisher(
            PoseStamped,
            '/graspnet/grasp_pose',
            10
        )
        self.grasp_info_pub = self.create_publisher(
            Float32MultiArray,
            '/graspnet/grasp_info',
            10
        )
        
        # 存储图像数据
        self.color_image = None
        self.depth_image = None
        self.image_header = None
        
        self.get_logger().info('GraspNet推理节点已启动')
    
    def camera_info_callback(self, msg):
        """相机内参回调"""
        if not self.camera_info_received:
            self.camera_info = msg
            self.camera_info_received = True
            self.get_logger().info('相机内参已接收')
    
    def color_callback(self, msg):
        """RGB图像回调"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "rgb8")
            self.color_image = np.array(cv_image, dtype=np.float32) / 255.0
            self.image_header = msg.header
        except Exception as e:
            self.get_logger().error(f'RGB图像处理失败: {str(e)}')
    
    def depth_callback(self, msg):
        """深度图像回调"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "32FC1")
            self.depth_image = np.array(cv_image, dtype=np.float32)
            
            if self.color_image is not None and self.camera_info_received:
                self.process_images()
        except Exception as e:
            self.get_logger().error(f'深度图像处理失败: {str(e)}')
    
    def process_images(self):
        """处理RGB-D图像并执行推理"""
        if self.color_image is None or self.depth_image is None:
            return
        
        try:
            # 创建点云
            camera_info = self.camera_info
            graspnet_camera = GraspNetCameraInfo(
                width=camera_info.width,
                height=camera_info.height,
                fx=camera_info.k[0],
                fy=camera_info.k[4],
                cx=camera_info.k[2],
                cy=camera_info.k[5],
                scale=1000.0
            )
            
            cloud = create_point_cloud_from_depth_image(
                self.depth_image,
                graspnet_camera,
                organized=True
            )
            
            # 获取有效点
            mask = (self.depth_image > 0)
            cloud_masked = cloud[mask]
            color_masked = self.color_image[mask]
            
            # 采样点
            if len(cloud_masked) >= self.num_point:
                idxs = np.random.choice(len(cloud_masked), self.num_point, replace=False)
            else:
                idxs1 = np.arange(len(cloud_masked))
                idxs2 = np.random.choice(
                    len(cloud_masked),
                    self.num_point - len(cloud_masked),
                    replace=True
                )
                idxs = np.concatenate([idxs1, idxs2], axis=0)
            
            cloud_sampled = cloud_masked[idxs]
            
            # 准备输入
            end_points = dict()
            cloud_sampled_tensor = torch.from_numpy(
                cloud_sampled[np.newaxis].astype(np.float32)
            ).to(self.device)
            end_points['point_clouds'] = cloud_sampled_tensor
            
            # 推理
            with torch.no_grad():
                end_points = self.net(end_points)
                grasp_preds = pred_decode(end_points)
            
            grasp_array = grasp_preds[0].detach().cpu().numpy()
            
            # 碰撞检测
            if self.collision_thresh > 0:
                try:
                    from graspnetAPI import GraspGroup
                    cloud_o3d = o3d.geometry.PointCloud()
                    cloud_o3d.points = o3d.utility.Vector3dVector(cloud_masked.astype(np.float32))
                    
                    gg = GraspGroup(grasp_array)
                    mfcdetector = ModelFreeCollisionDetector(
                        np.array(cloud_o3d.points),
                        voxel_size=self.voxel_size
                    )
                    collision_mask = mfcdetector.detect(
                        gg,
                        approach_dist=0.05,
                        collision_thresh=self.collision_thresh
                    )
                    gg = gg[~collision_mask]
                    grasp_array = gg.grasp_group_array
                except ImportError:
                    self.get_logger().warn('graspnetAPI未安装，跳过碰撞检测')
                except Exception as e:
                    self.get_logger().warn(f'碰撞检测失败: {str(e)}')
            
            # 选择最佳抓取姿态
            if len(grasp_array) > 0:
                # 按分数排序
                scores = grasp_array[:, 0]
                sorted_indices = np.argsort(scores)[::-1]
                best_grasp = grasp_array[sorted_indices[0]]
                
                self.publish_grasp_pose(best_grasp)
                self.publish_grasp_info(grasp_array[:self.max_grasps])
        except Exception as e:
            self.get_logger().error(f'推理过程出错: {str(e)}')
            import traceback
            self.get_logger().error(traceback.format_exc())
    
    def publish_grasp_pose(self, grasp):
        """
        发布抓取姿态
        
        Args:
            grasp: numpy array, 抓取数据 [score, width, height, depth, rotation_matrix(9), center(3), obj_id]
        """
        pose_msg = PoseStamped()
        pose_msg.header = self.image_header
        pose_msg.header.frame_id = self.camera_frame
        
        # 位置
        center = grasp[13:16]
        pose_msg.pose.position.x = float(center[0])
        pose_msg.pose.position.y = float(center[1])
        pose_msg.pose.position.z = float(center[2])
        
        # 旋转（从旋转矩阵转换为四元数）
        rotation_matrix = grasp[4:13].reshape(3, 3)
        quaternion = self.coordinate_transformer.rotation_matrix_to_quaternion(rotation_matrix)
        pose_msg.pose.orientation.x = float(quaternion[0])
        pose_msg.pose.orientation.y = float(quaternion[1])
        pose_msg.pose.orientation.z = float(quaternion[2])
        pose_msg.pose.orientation.w = float(quaternion[3])
        
        self.grasp_pose_pub.publish(pose_msg)
    
    def publish_grasp_info(self, grasps):
        """
        发布抓取信息（分数、宽度等）
        
        Args:
            grasps: numpy array, 多个抓取数据
        """
        info_msg = Float32MultiArray()
        info_msg.data = grasps.flatten().tolist()
        self.grasp_info_pub.publish(info_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GraspNetInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

