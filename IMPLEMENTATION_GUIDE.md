# GraspNet控制Franka Research 3实现指南

本文档详细说明如何基于GraspNet代码实现用ROS2控制Franka Research 3机器人，包括代码修改流程和设计原理。

## 一、系统架构设计

### 1.1 整体架构

```
┌─────────────┐     ┌──────────────────┐     ┌─────────────────┐
│  RGB-D相机  │────▶│ GraspNet推理节点  │────▶│ Franka控制节点  │
└─────────────┘     └──────────────────┘     └─────────────────┘
                           │                           │
                           ▼                           ▼
                    ┌──────────────┐          ┌──────────────┐
                    │  抓取姿态发布 │          │  机器人执行   │
                    └──────────────┘          └──────────────┘
```

### 1.2 为什么采用这种架构？

1. **模块化设计**: 将视觉推理和机器人控制分离，便于独立开发和调试
2. **ROS2消息传递**: 使用标准ROS2话题进行通信，易于集成其他ROS2节点
3. **坐标变换**: 自动处理相机坐标系到机器人坐标系的转换，提高鲁棒性

## 二、代码修改和增加流程

### 2.1 创建ROS2包结构

**为什么需要ROS2包？**
- ROS2提供了标准的消息传递机制和节点管理
- 便于与Franka的ROS2驱动集成
- 支持参数配置和启动文件管理

**创建的文件：**
- `package.xml`: ROS2包元数据
- `setup.py`: Python包安装配置
- `launch/`: 启动文件目录
- `config/`: 配置文件目录

### 2.2 GraspNet推理节点 (`graspnet_inference_node.py`)

#### 2.2.1 为什么需要这个节点？

原始GraspNet代码（`demo.py`）是从文件读取RGB-D图像进行推理。要实现实时控制，需要：
- 订阅ROS2图像话题
- 实时处理RGB-D数据流
- 发布抓取姿态供机器人使用

#### 2.2.2 主要修改点：

1. **图像订阅**:
```python
# 原始代码：从文件读取
color = np.array(Image.open('color.png'))
depth = np.array(Image.open('depth.png'))

# 修改后：订阅ROS2话题
self.color_sub = self.create_subscription(Image, '/camera/color/image_raw', ...)
self.depth_sub = self.create_subscription(Image, '/camera/depth/image_raw', ...)
```

**为什么这样修改？**
- 实现实时处理，而不是离线处理
- 与ROS2生态系统集成

2. **相机内参处理**:
```python
# 原始代码：从mat文件读取
meta = scio.loadmat('meta.mat')
intrinsic = meta['intrinsic_matrix']

# 修改后：从ROS2 CameraInfo消息获取
self.camera_info_sub = self.create_subscription(CameraInfo, ...)
```

**为什么这样修改？**
- 相机内参可能动态变化或需要校准
- 使用标准ROS2消息格式更通用

3. **抓取姿态发布**:
```python
# 原始代码：保存为npy文件或可视化
gg.save_npy(save_path)

# 修改后：发布ROS2 PoseStamped消息
self.grasp_pose_pub.publish(pose_msg)
```

**为什么这样修改？**
- 机器人控制节点需要实时接收抓取姿态
- ROS2消息格式便于坐标变换和传递

### 2.3 坐标变换模块 (`coordinate_transformer.py`)

#### 2.3.1 为什么需要坐标变换？

GraspNet在相机坐标系中检测抓取姿态，但Franka机器人需要在基坐标系中执行动作。必须进行坐标变换。

#### 2.3.2 实现原理：

1. **TF变换**: 使用ROS2的TF2库自动查找相机到机器人基坐标系的变换
2. **姿态变换**: 将PoseStamped从相机坐标系变换到机器人基坐标系
3. **旋转矩阵转换**: 将GraspNet输出的旋转矩阵转换为四元数（ROS2标准格式）

**为什么使用TF2？**
- TF2是ROS2的标准坐标变换库
- 支持动态坐标变换
- 自动处理变换链

### 2.4 Franka控制节点 (`franka_control_node.py`)

#### 2.4.1 为什么需要这个节点？

原始GraspNet代码只输出抓取姿态，不执行动作。需要：
- 接收抓取姿态
- 规划机器人路径
- 执行抓取序列

#### 2.4.2 抓取序列设计：

```
1. 预抓取位置（抓取位置上方approach_distance）
   ↓
2. 接近抓取位置
   ↓
3. 闭合夹爪
   ↓
4. 抬起物体
```

**为什么采用这种序列？**
- 预抓取位置避免碰撞
- 分步执行便于错误处理和安全检查

#### 2.4.3 MoveIt集成：

```python
# 使用MoveIt进行路径规划
planning_group = self.moveit.get_planning_component("panda_arm")
planning_group.set_goal_state_to_pose_target(pose_stamped_msg)
plan_result = planning_group.plan()
```

**为什么使用MoveIt？**
- MoveIt是ROS2的标准运动规划库
- 支持碰撞检测和路径优化
- 与Franka官方驱动兼容

### 2.5 启动文件 (`graspnet_franka.launch.py`)

#### 2.5.1 为什么需要启动文件？

- 统一管理多个节点
- 方便参数配置
- 简化启动流程

## 三、关键技术细节

### 3.1 点云处理流程

```python
# 1. 从深度图生成点云
cloud = create_point_cloud_from_depth_image(depth, camera_info)

# 2. 采样点云（GraspNet需要固定点数）
cloud_sampled = sample_points(cloud, num_point=20000)

# 3. 碰撞检测
collision_mask = mfcdetector.detect(gg, ...)
gg = gg[~collision_mask]
```

**为什么采样点云？**
- GraspNet模型输入需要固定数量的点
- 减少计算量，提高推理速度

### 3.2 抓取姿态选择

```python
# 按分数排序，选择最佳抓取
scores = grasp_array[:, 0]
sorted_indices = np.argsort(scores)[::-1]
best_grasp = grasp_array[sorted_indices[0]]
```

**为什么选择分数最高的？**
- GraspNet输出每个抓取的置信度分数
- 分数越高，抓取成功率越高

### 3.3 夹爪宽度控制

```python
# 从GraspNet输出获取抓取宽度
grasp_width = grasp[1]  # grasp数组的第2个元素

# 转换为Franka夹爪命令
gripper_width = min(max(grasp_width, 0.0), 0.08)  # 限制在0-0.08m
```

**为什么需要限制宽度？**
- Franka夹爪有物理限制
- 防止夹爪损坏

## 四、修改总结

### 4.1 新增文件

1. `ros2_graspnet_franka/`: ROS2包目录
   - `graspnet_inference_node.py`: GraspNet推理节点
   - `franka_control_node.py`: Franka控制节点
   - `coordinate_transformer.py`: 坐标变换工具
   - `package.xml`, `setup.py`: ROS2包配置
   - `launch/graspnet_franka.launch.py`: 启动文件
   - `config/default.yaml`: 配置文件

### 4.2 修改的文件

**无需修改原始GraspNet代码**，通过ROS2节点封装调用。

### 4.3 依赖关系

```
原始GraspNet代码（models/, utils/）
    ↓
ROS2节点（封装调用）
    ↓
ROS2消息（Image, PoseStamped）
    ↓
Franka控制（MoveIt/Franka驱动）
```

## 五、使用流程

### 5.1 准备工作

1. 安装ROS2和依赖包
2. 下载GraspNet预训练模型
3. 配置相机和机器人TF变换
4. 编译ROS2包

### 5.2 运行步骤

1. 启动相机驱动节点
2. 发布TF变换（相机到机器人）
3. 启动GraspNet和Franka控制节点
4. 机器人自动执行抓取

## 六、扩展建议

1. **多抓取候选**: 如果最佳抓取失败，尝试次优抓取
2. **抓取验证**: 抓取后验证是否成功
3. **错误恢复**: 添加错误处理和恢复机制
4. **可视化**: 添加RViz可视化抓取姿态
5. **性能优化**: 使用GPU加速推理，优化点云处理

## 七、常见问题

### Q1: 为什么坐标变换失败？
A: 检查TF树是否正确发布，使用`ros2 run tf2_tools view_frames`查看。

### Q2: 为什么路径规划失败？
A: 检查MoveIt配置，确保机器人状态正确，目标位置可达。

### Q3: 如何调整抓取参数？
A: 修改`config/default.yaml`或launch文件参数。

### Q4: 如何添加其他机器人支持？
A: 修改`franka_control_node.py`中的控制接口，适配其他机器人驱动。

