# FR5 俄罗斯方块抓取拼装项目 — 完整工作流

## TL;DR

> **核心目标**: 利用 FR5 机械臂、Gemini335 RGBD 相机和吸盘末端执行器，实现桌面俄罗斯方块的自动识别、抓取和拼装到网格框中。
>
> **关键交付**:
> - Gemini335 相机驱动安装与配置
> - 视觉感知管道（方块检测 + 位姿估计）
> - 手眼标定（相机到机器人基座）
> - 吸盘控制集成
> - MoveIt2 抓取-放置运动规划
> - 全系统状态机集成与错误处理
>
> **预计工作量**: **大**（6-8 周全职开发）

---

## 上下文

### 原始需求
利用 FR5 机械臂 + Gemini335 相机 + 自制吸盘抓取桌面上散落的俄罗斯方块，拼入带小格子和凸起的框内，自由拼满。

### 项目现状
- 工作空间: `/home/xia/frcobot_ws`（ROS2 Humble 工作空间）
- 已有包:
  - `tetris_control`: ROS2 Python 包，含 `motion_control_node`（ActionServer→ServoJ 桥接）+ `task_planner_node`（测试节点）
  - `frcobot_ros2`: 硬件驱动（ros2_control + command_server + fairino_msgs）
  - `fairino_description`: URDF + STL meshes
  - `fairino5_v6_moveit2_config`: MoveIt2 配置包
- 机器人控制器 IP: `192.168.58.2`
- 吸盘 (无品牌)，无真空传感器（初期）
- MoveIt2 已部分调通（RViz 可规划，未在真机上验证完整运动）

### 已确认信息
- 方块类型: **真实物理方块**，带颜色和形状，背后有凹槽
- 拼装框: **实体框**，中间划分小格，每格中央有凸起，可与方块凹槽配合
- 拼装目标: **自由拼满**
- 控制方式: **MoveIt2**（保留现有 motion_control_node 架构）
- 相机: **Gemini335**（驱动未装，需要安装 OrbbecSDK_ROS2 v2-main）
- ROS2: **Humble**

### 用户自填信息
用户会在 `docs/specs/` 下放置以下文件（自行创建目录）:
- 方块尺寸规格（STL 尺寸、每格大小、重量）
- 框的尺寸图纸（格数、格子大小、外形尺寸）
- 布局图（桌面大小、相机位置、机械臂基座位置）

---

## 工作目标

### 核心目标
设计一个完整的软硬件系统架构，使 FR5 机械臂能够：
1. 通过 Gemini335 相机识别桌面上散落的俄罗斯方块
2. 用吸盘吸取方块
3. 将方块拼入指定框内的网格中
4. 循环直到无可用方块或框满

### 具体交付
- 相机驱动安装与配置指南
- 视觉感知管道（方块检测 + 3D 位姿估计）
- 手眼标定流程
- 吸盘控制方案（含接线图和代码）
- MoveIt2 抓取-放置运动规划方案
- 全系统状态机设计
- 错误处理策略

### 必须包含
- ROS2 节点架构图和数据流
- TF 坐标树
- 阶段化开发计划
- 验收标准
- 硬件接线方案

### 显式不包含
- ❌ 不重新实现 ros2_control 硬件接口
- ❌ 不引入机器学习/深度学习方法
- ❌ 不构建 WebUI/前端界面
- ❌ 不需要特定拼装图案
- ❌ 不需要多机械臂协调
- ❌ 不需要动态避障
- ❌ 不构建仿真环境（除非硬件限制）

---

## 系统架构

### 节点架构

```
┌──────────────────────────────────────────────────────────────┐
│                     ROS2 Humble 系统                           │
│                                                               │
│  ┌─────────────────┐    ┌──────────────────────┐              │
│  │  Gemini335       │    │  MoveIt2             │              │
│  │  Camera Driver   │    │  (fairino5_v6_moveit2│              │
│  │  (orbbec_camera) │    │   _config)           │              │
│  │                  │    │                      │              │
│  │  /camera/color/  │    │  /arm_controller/    │              │
│  │   image_raw      │    │   follow_joint_      │              │
│  │  /camera/depth/  │    │   trajectory (Action)│              │
│  │   image_raw      │    │                      │              │
│  │  /camera/depth/  │    └──────────┬───────────┘              │
│  │   registered/    │               │                          │
│  │   points         │    ┌──────────▼───────────┐              │
│  └────────┬─────────┘    │  motion_control_node  │  ← 已有     │
│           │              │  (ActionServer → SDK) │              │
│           │              │                       │              │
│  ┌────────▼─────────┐    │  FR5 Robot.RPC()     │              │
│  │  vision_node      │    │  ServoJ()            │              │
│  │  (方块检测+位姿)   │    │  GetActualTCPPose()  │              │
│  │                   │    └──────────┬───────────┘              │
│  │  发布:            │               │                          │
│  │  /detected_blocks │    ┌──────────▼───────────┐              │
│  │  /block_poses     │    │  FR5 Robot Arm       │              │
│  └────────┬─────────┘    │  (192.168.58.2)       │              │
│           │              └───────────────────────┘              │
│           │                                                     │
│  ┌────────▼───────────────────────────────┐                    │
│  │  pick_and_place_node (状态机核心)       │                    │
│  │                                         │                    │
│  │  SCAN → PLAN → APPROACH → GRASP →      │                    │
│  │  LIFT → PLACE → RELEASE → RETREAT      │                    │
│  │                                         │                    │
│  │  MoveIt2 MoveGroupInterface             │                    │
│  │  Suction Control Service Client         │                    │
│  └─────────────────────────────────────────┘                    │
│                                                                  │
│  ┌─────────────────────────────────────────┐                    │
│  │  suction_control_node (吸盘控制)          │                    │
│  │  Service: /suction_control (SetBool)     │                    │
│  │  SetDO/SetToolDO → 电磁阀 → 吸盘          │                    │
│  └─────────────────────────────────────────┘                    │
└──────────────────────────────────────────────────────────────────┘
```

### TF 坐标树

```
base_link (FR5 基座)
├── flange_link (法兰盘)
│   └── suction_cup_link (吸盘中心, 需添加)
└── camera_link (Gemini335 固定安装)
    ├── camera_color_frame
    └── camera_depth_optical_frame
```

### 核心通讯接口

| 类型 | 名称 | 消息类型 | 说明 |
|------|------|----------|------|
| Topic | `/camera/color/image_raw` | `Image` | RGB 图像 |
| Topic | `/camera/depth/image_raw` | `Image` | 深度图 (16bit mm) |
| Topic | `/camera/depth_registered/points` | `PointCloud2` | 彩色点云 |
| Topic | `/joint_states` | `JointState` | 关节状态 (20Hz) |
| Topic | `/block_poses` | `PoseArray` | 方块位姿 (base_link) |
| Topic | `/detected_blocks` | `MarkerArray` | RViz 可视化 |
| Action | `/arm_controller/follow_joint_trajectory` | `FollowJointTrajectory` | 轨迹执行 |
| Service | `/suction_control` | `SetBool` | 吸盘开关 |
| Service | `/scan_table` | `Trigger` | 触发视觉扫描 |
| Service | `/start_pick_place` | `Trigger` | 启动抓取循环 |
| Service | `/fairino_remote_command_service` | `RemoteCmdInterface` | FR5 原始命令 |

---

## 验证策略

### 测试决策
- **自动化测试**: 无（ROS2 系统集成项目，节点级测试为主）
- **验证方式**: 
  - 节点级: `ros2 run` 测试单节点功能
  - 集成级: `ros2 launch` 完整系统测试
  - 硬件级: 真机验证每个阶段里程碑

### QA 策略
每个阶段完成后必须验证以下内容：

**阶段 1 验证**:
- `ros2 topic echo /camera/color/image_raw` → 有图像数据
- `ros2 topic echo /camera/depth/image_raw` → 有深度数据
- RViz 中显示点云 → 正常
- FR5 SDK 连接成功 → `GetActualJointPos()` 返回合理值

**阶段 2 验证**:
- `ros2 run tf2_echo camera_link base_link` → 稳定变换, 抖动<5mm

**阶段 3 验证**:
- `ros2 service call /scan_table std_srvs/srv/Trigger` → 返回方块数量
- `ros2 topic echo /block_poses` → 位姿在合理范围内

**阶段 4 验证**:
- `ros2 service call /suction_control std_srvs/srv/SetBool "{data: true}"` → 吸盘开启
- `ros2 service call /suction_control std_srvs/srv/SetBool "{data: false}"` → 吸盘关闭

**阶段 5 验证**:
- MoveIt2 规划到预定义抓取位姿 → 成功
- 机械臂按规划路径运动 → 姿态正确

**阶段 6-7 验证**:
- 完整 pick-and-place 周期 < 30s
- 连续 5 次成功率 ≥ 80%
- 错误处理不崩溃

---

## 执行策略

### 实现阶段

#### 阶段 1: 环境准备与驱动安装 (Week 1-2)

**任务**: Gemini335 相机驱动安装 + FR5 SDK 通信验证

**步骤**:
1. 克隆 OrbbecSDK_ROS2 v2-main 分支到 `src/`
2. 安装依赖 (`rosdep install`) 并编译 (`colcon build`)
3. 安装 udev 规则，连接相机并测试
4. 使用 RViz 验证点云和 RGB 图像
5. 创建 `camera.launch.py` 封装启动参数
6. 验证 FR5 Python SDK 连通性
7. 添加 `suction_cup_link` 到 URDF

**验证命令**:
```bash
# 相机
ros2 launch tetris_control camera.launch.py
rviz2  # 添加 PointCloud2 → /camera/depth_registered/points

# FR5 SDK
python3 -c "from fairino import Robot; r=Robot.RPC('192.168.58.2'); print(r.GetActualJointPos())"
```

---

#### 阶段 2: 相机标定与手眼标定 (Week 2-3)

**任务**: 获取相机内参 + 标定 camera_link → base_link 变换

**步骤**:
1. (可选) 使用 `camera_calibration` 验证 Gemini335 内参
2. 打印 ARUCO/棋盘格标定板
3. 固定在机械臂末端
4. 运行多组（≥10组）数据采集
5. 校验标定结果，写入 static_transform_publisher

**手动标定方法**:
- 每组记录: 机械臂 TCP 位姿 (base→flange) + 标定板位姿 (camera→board)
- 用 Tsai-Lenz 算法求解 camera→base 变换
- 验证: 标定误差 < 5mm

---

#### 阶段 3: 视觉感知管道 (Week 3-4)

**任务**: 创建 `vision_node`，实现方块检测和位姿估计

**方案: 2D 颜色检测 + 深度投影**

**节点设计**:
- 订阅: `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/color/camera_info`
- 服务: `/scan_table` (Trigger)
- 发布: `/block_poses` (PoseArray, base_link), `/detected_blocks` (MarkerArray)

**颜色检测参数**（需实际标定）:

| 颜色 | H 范围 | S 范围 | V 范围 |
|------|--------|--------|--------|
| 红 | 0-10,170-180 | 50-255 | 50-255 |
| 蓝 | 100-130 | 50-255 | 50-255 |
| 绿 | 40-80 | 50-255 | 50-255 |
| 黄 | 20-35 | 50-255 | 50-255 |
| 紫 | 130-160 | 50-255 | 50-255 |

**深度投影**:
```python
def pixel_to_3d(u, v, depth, K):
    z = depth[v,u] / 1000.0  # mm → m
    if z == 0: return None
    x = (u - K[2]) * z / K[0]
    y = (v - K[5]) * z / K[4]
    return (x, y, z)
```

---

#### 阶段 4: 吸盘控制集成 (Week 4)

**任务**: 创建 `suction_control_node`，实现吸盘 ROS2 service

**方案 A (推荐)**: FR5 控制器 SetDO
```python
robot.SetDO(id=0, status=1, smooth=0, block=0)  # 吸
robot.SetDO(id=0, status=0, smooth=0, block=0)  # 放
```
接线: FR5 DO0 → 继电器 → 电磁阀 → 真空发生器 → 吸盘

**方案 B (备用)**: USB 继电器模块
```python
serial.Serial('/dev/ttyUSB0', 9600).write(b'\xA0\x01\x01\xA2')  # 开
```

**节点**: ROS2 Service `/suction_control` (SetBool)

**气路**:
```
气泵 → 三联件 → 真空发生器 → 电磁阀 → 真空压力开关(可选) → 吸盘
                                    ↑
                               继电器 ← FR5 DO0
```

---

#### 阶段 5: 抓取-放置运动规划 (Week 5-6)

**任务**: 用 MoveIt2 实现抓取-放置动作序列

**预定义位姿配置文件** (`config/poses.yaml`):

```yaml
home_joints: [0, -45, 90, -90, -45, 0]  # 度
approach_offset_z: 0.08    # 抓取前上方 8cm
retreat_offset_z: 0.10     # 抓起后上升 10cm
```

**动作序列**:
```
HOME → SCAN_POSE (MoveJ)
  → SCAN (触发视觉)
  → APPROACH (MoveL 到方块上方)
  → PICK (MoveL 下降到表面)
  → SUCTION ON → 等待 0.5s
  → RETREAT (MoveL 上升)
  → PLACE_POSE (MoveJ 到目标格子上方)
  → PLACE (MoveL 下降到格子)
  → SUCTION OFF → 等待 0.3s
  → RETREAT (MoveL 上升)
  → HOME (MoveJ)
```

**关键**:
- 接近/离开用 MoveL (笛卡尔直线)，运输用 MoveJ
- 接近段速度 10%，运输段 30%
- 使用 MoveIt2 的 `compute_cartesian_path` 做直线
- 网格占用用 2D 布尔数组跟踪

---

#### 阶段 6: 全系统状态机集成 (Week 6-7)

**任务**: 创建 `pick_and_place_node`，整合所有子系统

**状态机**:
```
IDLE
  → (收到 /start_pick_place)
  → SCAN: 调用 /scan_table，获取方块列表
  → 无方块 → IDLE (完成)
  → PICK_PLAN: MoveIt2 规划到目标方块
  → APPROACH: 执行规划
  → PICK: 直线下降 → 开吸盘 → 检测
  → LIFT: 直线上升
  → PLACE_PLAN: 找空位 → 规划路径
  → PLACE_APPROACH: 执行规划
  → PLACE: 直线下降 → 关吸盘
  → RETREAT: 直线上升
  → 回到 SCAN
```

**状态枚举**:
```python
class State(Enum):
    IDLE, SCAN, PICK_PLAN, APPROACH, PICK, LIFT, 
    PLACE_PLAN, PLACE_APPROACH, PLACE, RETREAT, ERROR = range(11)
```

---

#### 阶段 7: 调试、优化与错误处理 (Week 7-8)

**错误处理矩阵**:

| 错误 | 检测 | 处理 |
|------|------|------|
| 吸盘未吸住 | 微抬检测/超时 | 重试 2 次 → 跳过 |
| 规划失败 | 空轨迹 | 偏移重试 → 跳过 |
| 中途掉件 | 超时 | 回 home |
| 相机断连 | 话题超时 | 暂停并告警 |
| 不可达方块 | 规划失败 | 标记跳过 |
| 两个方块挨在一起 | 深度间断 | 各自检测或跳过 |

**性能目标**:
- 单方块检测: < 1s
- 单次规划: < 2s
- 完整周期: < 30s
- 成功率: > 90%

**调试工具**:
```bash
# TF 检查
ros2 run tf2_tools view_frames.py

# 录制/回放
ros2 bag record -o tetris_run /camera/color/image_raw /joint_states /block_poses

# 单步吸盘测试
ros2 service call /suction_control std_srvs/srv/SetBool "{data: true}"
```

---

## 验收标准

### 阶段验收

- [ ] **P1**: Gemini335 在 RViz 中显示彩色点云 | FR5 SDK GetActualJointPos() 可调用
- [ ] **P2**: TF `camera_link → base_link` 稳定，平移误差 < 5mm
- [ ] **P3**: `/scan_table` 返回桌面上方块列表 | `rviz2` 可见 MarkerArray
- [ ] **P4**: `/suction_control` service 可正常开关吸盘
- [ ] **P5**: MoveIt2 规划到目标位姿成功并可执行
- [ ] **P6**: 状态机完成单方块完整 pick-and-place 周期
- [ ] **P7**: 连续 5 方块成功率 ≥ 80% | 错误处理不崩溃

### 最终验收
- [ ] 完整系统启动后可自动识别、抓取、拼装
- [ ] 连续 20 次循环无卡死
- [ ] 空桌面/框满时正确回到 IDLE
- [ ] 各异常情况可正确处理

---

## 硬件接线参考

### 气路
```
空压机 → 三联件(0.4-0.6MPa) → 真空发生器 → 电磁阀 → 吸盘
                                           ↑
                                      继电器 ← FR5 DO0
```

### 典型硬件清单
| 组件 | 参考型号 | 价格 |
|------|----------|------|
| 真空发生器 | SMC ZK2A12K5AL-08 | ¥200-400 |
| 吸盘(硅胶波纹) | SMC ZP2-TB10UN-04 | ¥30-80 |
| 继电器模块 | 2路5V继电器 | ¥10-20 |
| 气管 | PU 4mm | ¥15 |
| 电磁阀(二位三通) | 通用24V | ¥50-100 |

---

## 项目文件结构

```
frcobot_ws/
├── docs/
│   └── tetris-pick-and-place-workflow.md     ← (用户自行复制)
├── src/
│   ├── tetris_control/                       ← 主要开发包
│   │   ├── config/
│   │   │   ├── poses.yaml                    ← 预定义位姿
│   │   │   ├── color_ranges.yaml             ← HSV 参数
│   │   │   └── suction_params.yaml           ← 吸盘参数
│   │   ├── launch/
│   │   │   ├── camera.launch.py              ← 相机
│   │   │   └── tetris_system.launch.py       ← 全系统
│   │   ├── tetris_control/
│   │   │   ├── vision_node.py                ← 新建
│   │   │   ├── suction_control_node.py       ← 新建
│   │   │   ├── pick_and_place_node.py        ← 新建
│   │   │   ├── calibration_node.py           ← 新建
│   │   │   ├── motion_control_node.py        ← 已有
│   │   │   ├── task_planner_node.py          ← 已有
│   │   │   └── fairino/                      ← 已有 SDK
│   ├── frcobot_ros2/                         ← 不动
│   └── OrbbecSDK_ROS2/                       ← 新增
└── (已有 build/ install/ log/)
```

---

## 提交策略

- **第一次提交**: 系统架构文档定稿 + 文件结构创建
- **后续提交**: 每个阶段完成后提交
- **提交格式**: `feat(tetris): stage N - description`

---

## 成功标准

### 验证命令
```bash
# 最终系统验证
ros2 launch tetris_control tetris_system.launch.py
ros2 service call /start_pick_place std_srvs/srv/Trigger "{}"
# 期望: 机械臂自动完成所有方块的识别和拼装

# 监控
ros2 topic echo /block_poses
ros2 topic echo /pick_and_place_state
```

### 最终检查清单
- [ ] 所有硬件驱动正常工作
- [ ] 手眼标定完成
- [ ] 视觉可检测方块
- [ ] 吸盘可正常控制
- [ ] MoveIt2 轨迹规划成功
- [ ] 完整状态机闭环运行
- [ ] 错误处理覆盖所有预期场景
- [ ] 连续运行稳定
