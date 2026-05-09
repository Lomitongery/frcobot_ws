# FR5 俄罗斯方块项目 — 节点通信与运动测试 运行手册

## 通信架构（MoveIt2 标准管线）

```
                     ┌───────────────────────┐
                     │  move_group (MoveIt2)  │
                     │                       │
                     │  KDL Kinematics       │
                     │  Collision Checking   │
                     │  Path Planning        │
                     └───────┬───────────────┘
                             │
        ┌────────────────────┼────────────────────┐
        │                    │                    │
        ▼                    ▼                    ▼
 /compute_ik            /joint_states     FollowJointTrajectory
 (GetPositionIK)                          Action
        │                    ▲                    │
        ▼                    │                    ▼
 task_planner_node ─── /tcp_pose ──── motion_control_node
─────────────────                    ────────────────────
 获取当前 TCP 位姿                    ActionServer @
 计算目标 (Z+100mm)                    /fairino5_controller/
 调用 MoveIt2 IK                      follow_joint_trajectory
 构建轨迹 Goal                            │
 ActionClient.send ──────────────────────→ ServoJ() → FR5
 result_callback ←────────────────────── goal_handle.succeed()
```

**关键变化**: IK 解算从 SDK `GetInverseKin()` → MoveIt2 `move_group` 的 `/compute_ik` 服务（KDL 运动学插件），完全使用 MoveIt2 规划管线。

---

## 前置条件

| 项目 | 要求 |
|------|------|
| FR5 控制器 | 已上电，网线连接到上位机 |
| 控制器 IP | `192.168.58.2` |
| 示教器模式 | 自动模式 |
| ROS2 | Humble |
| MoveIt2 | `ros-humble-moveit*` 系列已安装 |
| Python 环境 | `fairino` SDK 已安装 |
| 工作空间 | `/home/xia/frcobot_ws` |

---

## 第一步：编译

```bash
cd /home/xia/frcobot_ws
colcon build --packages-select tetris_control --symlink-install
source install/setup.bash
```

---

## 第二步：启动全系统

```bash
source /home/xia/frcobot_ws/install/setup.bash
ros2 launch tetris_control tetris_moveit.launch.py
```

此 launch 文件同时启动三个组件：
1. **move_group** (MoveIt2 规划引擎)
2. **motion_control_node** (FR5 执行桥接)
3. **task_planner_node** (任务编排)

### 预期输出

**move_group**:
```
[INFO] [move_group]: MoveGroup debug mode: false
[INFO] [move_group]: Listening for planning requests on /compute_ik, ...
```

**motion_control_node**:
```
[INFO] [motion_control_node]: Connecting to FR5 robot (192.168.58.2)...
[INFO] [motion_control_node]: Robot enabled in auto mode
[INFO] [motion_control_node]: Motion control node ready.
```

**task_planner_node**:
```
[INFO] [task_planner_node]: Task planner ready (MoveIt2 IK). Waiting for /tcp_pose...
============================================================
[INFO] [task_planner_node]: CURRENT TCP POSE (base frame):
[INFO] [task_planner_node]:   Position → X: -34.0 mm  Y: -566.7 mm  Z: 307.9 mm
[INFO] [task_planner_node]:   Attitude → Rx: 84.37°  Ry: 9.01°  Rz: 0.14°
============================================================
[INFO] [task_planner_node]: Target Cartesian: X=-34.0 Y=-566.7 Z=407.9 ...
[INFO] [task_planner_node]: Calling MoveIt2 /compute_ik (KDL kinematics)...
[INFO] [task_planner_node]: MoveIt2 IK solution [rad]: j1=-1.366 j2=-1.694 ...
[INFO] [task_planner_node]: Sending MoveIt2-planned trajectory ...
[INFO] [task_planner_node]: Goal accepted, executing...
============================================================
[INFO] [task_planner_node]: MOTION COMPLETE (MoveIt2 planned trajectory)
[INFO] [task_planner_node]:   Action: Z +100mm → Z=407.9mm
[INFO] [task_planner_node]:   IK Engine: MoveIt2 KDL Kinematics Plugin
[INFO] [task_planner_node]:   Result: SUCCESSFUL
============================================================
```

---

## 话题与服务

| 名称 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/tcp_pose` | Float64MultiArray | motion → planner | `[x,y,z,rx,ry,rz]` mm,° |
| `/joint_states` | JointState | motion → move_group | 6 关节弧度 |
| `/compute_ik` | GetPositionIK Service | planner → move_group | MoveIt2 KDL IK |
| `/fairino5_controller/follow_joint_trajectory` | FollowJointTrajectory Action | planner → motion | 轨迹执行 |

---

## 手动验证

```bash
source /home/xia/frcobot_ws/install/setup.bash

# 查看实时 TCP 位姿
ros2 topic echo /tcp_pose

# 手动调用 MoveIt2 IK
ros2 service call /compute_ik moveit_msgs/srv/GetPositionIK "{
  ik_request: {
    group_name: 'fairino5_v6_group',
    ik_link_name: 'wrist3_link',
    pose_stamped: {
      header: {frame_id: 'base_link'},
      pose: {
        position: {x: -0.034, y: -0.567, z: 0.408},
        orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
      }
    },
    timeout: {sec: 1},
    avoid_collisions: true
  }
}"
```

---

## 故障排查

| 现象 | 可能原因 | 解决方法 |
|------|----------|----------|
| `/compute_ik service not available` | move_group 未启动 | 确认 launch 正常，检查 move_group 进程 |
| `MoveIt2 IK failed` | 目标点不可达 | 调整 Z 增量或坐标 |
| `Goal rejected` | ActionServer 未就绪 | 确认 motion_control_node 已连机械臂 |
| `RobotEnable failed` | 控制器未就绪 | 检查上电、示教器模式 |

---

## 已知问题与修复记录

### 问题 1: `IsMoveDone()` 不存在
- **原因**: SDK 方法名为 `GetRobotMotionDone()`
- **修复**: 代码已移除该调用

### 问题 2: `GetInverseKin()` 参数不匹配
- **原因**: SDK 签名为 `GetInverseKin(self, type, desc_pos, config=-1)`
- **修复**: 不再使用 SDK IK，改用 MoveIt2 KDL IK 引擎

### 问题 3: 架构重构为 MoveIt2 标准管线
- **原因**: 之前的实现绕过 MoveIt2，直接在 task_planner 中调 SDK IK
- **修复**: task_planner_node 调用 MoveIt2 `/compute_ik` 服务（KDL 运动学），move_group 作为规划引擎，motion_control_node 作为执行桥接

---

## 文件结构

```
tetris_control/
├── launch/
│   ├── tetris_moveit.launch.py       ← MoveIt2 全系统启动
│   └── task_planner.launch.py        ← (旧) 单节点启动
├── tetris_control/
│   ├── motion_control_node.py        ← ActionServer @ /fairino5_controller/...
│   ├── task_planner_node.py          ← MoveIt2 IK + ActionClient
│   └── fairino/                      ← FR5 SDK
```
