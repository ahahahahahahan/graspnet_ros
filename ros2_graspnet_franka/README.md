# ROS2 GraspNet Franka集成

本包实现了GraspNet与Franka Research 3机器人的ROS2集成，实现基于视觉的自动抓取功能。

## 功能概述

- **GraspNet推理节点**: 订阅RGB-D图像，使用GraspNet模型检测抓取姿态
- **Franka控制节点**: 接收抓取姿态，控制Franka机器人执行抓取动作
- **坐标变换**: 自动处理相机坐标系到机器人基坐标系的转换

## 系统架构

```
RGB-D相机 → GraspNet推理节点 → 抓取姿态 → Franka控制节点 → 机器人执行
```

### 节点说明

1. **graspnet_inference_node**: 
   - 订阅: `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/color/camera_info`
   - 发布: `/graspnet/grasp_pose`, `/graspnet/grasp_info`
   - 功能: 处理RGB-D图像，运行GraspNet推理，输出最佳抓取姿态

2. **franka_control_node**:
   - 订阅: `/graspnet/grasp_pose`, `/graspnet/grasp_info`
   - 功能: 接收抓取姿态，规划路径，控制机器人执行抓取序列

## 安装依赖

### ROS2依赖
```bash
sudo apt-get install ros-humble-sensor-msgs ros-humble-geometry-msgs \
  ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-cv-bridge \
  ros-humble-moveit ros-humble-franka-ros
```

### Python依赖
确保已安装GraspNet所需的所有依赖（见主目录requirements.txt），以及：
```bash
pip install opencv-python cv-bridge
```

## 使用方法

### 1. 编译ROS2包

```bash
cd <your_ros2_workspace>/src
# 将ros2_graspnet_franka包复制到此目录
cd ..
colcon build --packages-select ros2_graspnet_franka
source install/setup.bash
```

### 2. 配置参数

编辑`config/default.yaml`或通过launch参数设置：
- `checkpoint_path`: GraspNet模型checkpoint路径
- `camera_frame`: 相机坐标系名称（需要与TF树匹配）
- `robot_base_frame`: 机器人基坐标系名称

### 3. 设置TF变换

确保相机坐标系到机器人基坐标系的TF变换已发布：
```bash
ros2 run tf2_ros static_transform_publisher x y z qx qy qz qw camera_link panda_link0
```

### 4. 启动节点

```bash
ros2 launch ros2_graspnet_franka graspnet_franka.launch.py \
  checkpoint_path:=/path/to/checkpoint-rs.tar \
  camera_frame:=camera_link \
  robot_base_frame:=panda_link0
```

## 抓取序列

机器人执行以下抓取序列：

1. **预抓取**: 移动到抓取位置上方（距离`approach_distance`）
2. **接近**: 移动到抓取位置
3. **抓取**: 闭合夹爪
4. **抬起**: 将物体抬起

## 坐标系说明

- **相机坐标系** (`camera_link`): RGB-D相机的坐标系
- **机器人基坐标系** (`panda_link0`): Franka机器人的基坐标系
- 抓取姿态首先在相机坐标系中检测，然后自动变换到机器人基坐标系

## 注意事项

1. **模型checkpoint**: 需要下载GraspNet预训练模型（推荐使用realsense模型）
2. **TF变换**: 必须正确设置相机到机器人的TF变换
3. **MoveIt配置**: 如果使用MoveIt，需要正确配置Franka的MoveIt配置包
4. **安全**: 首次运行时建议在仿真环境中测试

## 故障排除

- **坐标变换失败**: 检查TF树是否正确发布，使用`ros2 run tf2_tools view_frames`查看
- **推理失败**: 检查checkpoint路径是否正确，模型是否加载成功
- **路径规划失败**: 检查MoveIt配置，确保机器人状态正确

