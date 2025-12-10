# 快速开始指南

## 一、代码修改和增加流程总结

### 1. 新增的ROS2包结构

```
ros2_graspnet_franka/
├── __init__.py                          # Python包初始化
├── package.xml                          # ROS2包元数据
├── setup.py                             # Python包安装配置
├── CMakeLists.txt                       # CMake构建配置
├── coordinate_transformer.py            # 坐标变换工具
├── graspnet_inference_node.py           # GraspNet推理节点
├── franka_control_node.py              # Franka控制节点
├── launch/
│   └── graspnet_franka.launch.py       # 启动文件
├── config/
│   └── default.yaml                     # 配置文件
└── README.md                            # 包说明文档
```

### 2. 修改流程说明

#### 步骤1: 创建ROS2包结构
**为什么**: ROS2包提供了标准的消息传递、参数管理和节点生命周期管理

**操作**: 
- 创建`ros2_graspnet_franka`目录
- 添加`package.xml`和`setup.py`定义包依赖
- 创建`CMakeLists.txt`用于构建

#### 步骤2: 封装GraspNet推理为ROS2节点
**为什么**: 原始代码从文件读取图像，需要改为实时订阅ROS2图像话题

**修改点**:
- `demo.py` → `graspnet_inference_node.py`
- 文件读取 → ROS2话题订阅
- 保存结果 → 发布ROS2消息

**关键代码变化**:
```python
# 原始: 从文件读取
color = Image.open('color.png')

# 修改后: 订阅ROS2话题
self.color_sub = self.create_subscription(Image, '/camera/color/image_raw', ...)
```

#### 步骤3: 添加坐标变换模块
**为什么**: GraspNet在相机坐标系检测，Franka需要在基坐标系执行

**新增文件**: `coordinate_transformer.py`
- 使用TF2进行坐标变换
- 旋转矩阵转四元数

#### 步骤4: 创建Franka控制节点
**为什么**: 原始代码只输出抓取姿态，不执行动作

**新增文件**: `franka_control_node.py`
- 订阅抓取姿态
- 规划路径（使用MoveIt）
- 执行抓取序列

#### 步骤5: 创建启动和配置文件
**为什么**: 统一管理参数，简化启动流程

**新增文件**:
- `launch/graspnet_franka.launch.py`: 启动所有节点
- `config/default.yaml`: 参数配置

## 二、为什么这样修改？

### 2.1 架构设计原因

1. **模块化分离**
   - 视觉推理和控制分离，便于独立开发和调试
   - 每个节点职责单一，易于维护

2. **ROS2标准接口**
   - 使用标准ROS2消息类型，易于集成其他ROS2节点
   - 支持参数配置和动态重配置

3. **坐标变换自动化**
   - 使用TF2自动处理坐标变换
   - 支持动态坐标变换，适应相机位置变化

### 2.2 技术选择原因

1. **MoveIt路径规划**
   - 标准ROS2运动规划库
   - 支持碰撞检测和路径优化
   - 与Franka官方驱动兼容

2. **TF2坐标变换**
   - ROS2标准坐标变换库
   - 自动管理变换树
   - 支持时间同步

3. **PoseStamped消息**
   - 标准ROS2姿态消息格式
   - 包含坐标系和时间戳
   - 便于坐标变换

## 三、使用流程

### 3.1 安装依赖

```bash
# ROS2依赖
sudo apt-get install ros-humble-sensor-msgs \
  ros-humble-geometry-msgs ros-humble-tf2-ros \
  ros-humble-cv-bridge ros-humble-moveit

# Python依赖（已在requirements.txt中）
pip install opencv-python
```

### 3.2 编译ROS2包

```bash
cd <your_ros2_workspace>/src
# 将ros2_graspnet_franka包复制到此目录
cd ..
colcon build --packages-select ros2_graspnet_franka
source install/setup.bash
```

### 3.3 配置参数

编辑`ros2_graspnet_franka/config/default.yaml`:
- `checkpoint_path`: GraspNet模型路径
- `camera_frame`: 相机坐标系名称
- `robot_base_frame`: 机器人基坐标系名称

### 3.4 设置TF变换

```bash
# 发布相机到机器人的静态TF变换
ros2 run tf2_ros static_transform_publisher \
  x y z qx qy qz qw camera_link panda_link0
```

### 3.5 启动系统

```bash
ros2 launch ros2_graspnet_franka graspnet_franka.launch.py \
  checkpoint_path:=/path/to/checkpoint-rs.tar
```

## 四、数据流说明

```
RGB-D相机
    ↓ (Image消息)
GraspNet推理节点
    ├─ 点云生成
    ├─ GraspNet推理
    ├─ 碰撞检测
    └─ 选择最佳抓取
    ↓ (PoseStamped消息)
坐标变换模块
    └─ 相机坐标系 → 机器人基坐标系
    ↓ (PoseStamped消息)
Franka控制节点
    ├─ 路径规划（MoveIt）
    ├─ 预抓取位置
    ├─ 接近抓取位置
    ├─ 闭合夹爪
    └─ 抬起物体
    ↓
Franka机器人执行
```

## 五、关键参数说明

| 参数 | 说明 | 默认值 |
|------|------|--------|
| `checkpoint_path` | GraspNet模型路径 | 需设置 |
| `num_point` | 点云采样点数 | 20000 |
| `collision_thresh` | 碰撞检测阈值 | 0.01 |
| `approach_distance` | 预抓取距离 | 0.1m |
| `grasp_width` | 抓取宽度 | 0.04m |
| `camera_frame` | 相机坐标系 | camera_link |
| `robot_base_frame` | 机器人基坐标系 | panda_link0 |

## 六、扩展建议

1. **多抓取候选**: 如果最佳抓取失败，尝试次优抓取
2. **抓取验证**: 抓取后验证是否成功（力反馈/视觉验证）
3. **错误恢复**: 添加错误处理和恢复机制
4. **可视化**: 在RViz中可视化抓取姿态
5. **性能优化**: GPU加速推理，优化点云处理

## 七、常见问题

**Q: 坐标变换失败怎么办？**
A: 检查TF树是否正确发布: `ros2 run tf2_tools view_frames`

**Q: 路径规划失败？**
A: 检查MoveIt配置，确保目标位置在机器人工作空间内

**Q: 如何调整抓取参数？**
A: 修改`config/default.yaml`或通过launch参数传递

