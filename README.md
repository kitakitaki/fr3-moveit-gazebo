# FR3 MoveIt 2 + Gazebo Harmonic 仿真

目标：在容器化环境里把 Franka Research 3 跑通三个层次——**能看（RViz）→ 能规划（MoveIt 2）→ 有物理（Gazebo）**。

## 当前状态

| 能力 | 状态 | 说明 |
|---|---|---|
| Docker 环境 | ✅ 可用 | 镜像 `robotics-coursework:jazzy-harmonic`（约 6.7 GB） |
| 工作空间编译 | ✅ 完成 | `franka_ros2_ws/install` |
| Gazebo bringup 包 | ✅ 已补齐 | 之前被 `--packages-ignore` 跳过，已单独编译 |
| MoveIt 规划（假硬件） | ✅ 已验证 | Plan + Execute 可驱动关节；控制器改用 `position` 接口，见 BUG-001 |
| MoveIt + Gazebo 闭环 | ⬜ 待实现 | Gazebo 侧缺 `fr3_arm_controller`，见「阶段 C」 |

## 环境

- Ubuntu 24.04（WSL2）
- ROS 2 Jazzy / MoveIt 2 / Gazebo Harmonic（gz sim 8）
- Franka ROS 2 `v3.6.0`

项目目录挂载到容器的 `/workspace`，删除容器不会影响源码和编译产物。

```yaml
# compose.yaml 关键部分
volumes:
  - .:/workspace                      # 源码双向同步
  - /tmp/.X11-unix:/tmp/.X11-unix:rw  # RViz / Gazebo 显示到 WSLg
```

## 新机器还原缺失资产

为了控制仓库体积，以下内容**不在版本控制内**，clone 后必须补齐才能渲染模型：

| 目录 | 体积 | 用途 |
|---|---|---|
| `franka_ros2_ws/src/franka_description/meshes/` | ~190 MB | RViz / Gazebo 的网格模型 |
| `olvx_descriptions_module/` | ~127 MB | 与 FR3 无关 |
| `zed_description/` | ~8.6 MB | 与 FR3 无关 |

补齐网格（版本需与 `franka_ros2_ws/src/dependency.repos` 一致，当前锁定 `2.9.0`）：

```bash
cd franka_ros2_ws/src
git clone --depth 1 --branch 2.9.0 \
  https://github.com/frankarobotics/franka_description.git /tmp/fd
cp -r /tmp/fd/meshes franka_description/
rm -rf /tmp/fd
```

后两个包只在用到对应硬件时才需要，按 `dependency.repos` 另行拉取即可。

## 进入开发容器

```bash
cd /home/violet/projects/robotics
docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp robotics bash
```

容器内每次都需加载环境：

```bash
source /opt/ros/jazzy/setup.bash
source /workspace/franka_ros2_ws/install/setup.bash
```

> 第二条把 `franka_ros2_ws/install` 叠加到 underlay 之上，不改它 `ros2` 就找不到 `franka_description`、`franka_gazebo_bringup`。

## 阶段 A：MoveIt 2 规划（假硬件）

不启动 Gazebo，先验证「规划链路」本身是通的。

```bash
ros2 launch franka_fr3_moveit_config moveit.launch.py \
  robot_ip:=dont-care \
  use_fake_hardware:=true
```

| 参数 | 含义 |
|---|---|
| `robot_ip:=dont-care` | 不连真机，随便填 |
| `use_fake_hardware:=true` | 用 `ros2_control` 假硬件接口，无物理 |
| `use_rviz:=false` | 不弹 RViz（可选） |
| `load_gripper:=true` | 加载夹爪 |

**验收**

```bash
ros2 control list_controllers     # fr3_arm_controller 和 joint_state_broadcaster 应为 active
ros2 action list | grep follow_joint_trajectory
```

RViz 里用 **MotionPlanning** 面板拖目标位姿 → `Plan` → `Execute`。`Plan` 只算，`Execute` 才下发。

**关键配置文件**（`franka_fr3_moveit_config/config/`）

| 文件 | 作用 |
|---|---|
| `kinematics.yaml` | IK 求解器选择与超时 |
| `ompl_planning.yaml` | 采样规划器参数（RRTConnect 等） |
| `fr3_controllers.yaml` | MoveIt 侧控制器名与 action 映射 |
| `fr3_ros_controllers.yaml` | `controller_manager` 的控制器定义（假硬件时使用） |
| `fr3_joint_limits.yaml` | 位置/速度/加速度限幅 |

## 阶段 B：Gazebo 物理仿真

单独验证物理引擎与 `gz_ros2_control`。

```bash
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py \
  robot_type:=fr3 \
  load_gripper:=true \
  controller:=joint_impedance_example_controller
```

| 参数 | 可选值 | 默认 |
|---|---|---|
| `robot_type` | `fr3` / `fp3` / `fer` | `fr3` |
| `load_gripper` | `true` / `false` | `false` |
| `controller` | 见下表 | `gravity_compensation_example_controller` |
| `gz_args` | 传给 gz sim 的参数 | `-r empty.sdf` |
| `rviz` | `true` / `false` | `true` |
| `gz_version` | Gazebo Sim 主版本 | `8`（对应 Harmonic） |

可选控制器（定义在 `franka_gazebo_bringup/config/franka_gazebo_controllers.yaml`）：

- `gravity_compensation_example_controller` —— 抗重力保持当前姿态
- `joint_position_example_controller` —— 关节位置指令
- `joint_velocity_example_controller` —— 关节速度指令
- `joint_impedance_example_controller` —— 关节阻抗（刚度/阻尼可调）
- `cartesian_impedance_example_controller` —— 笛卡尔阻抗
- `model_example_controller` —— 只发布动力学模型量

**验收**

- Gazebo 窗口出现机械臂，且**受重力影响**（这是它和 RViz 的本质区别）
- `ros2 topic hz /joint_states` 稳定在 100 Hz 左右
- `ros2 control list_controllers` 显示所选控制器 `active`

## 阶段 C：把 MoveIt 接到 Gazebo（核心工作）

### 问题

两条路径各起一套 `controller_manager`，会互相抢控制器和 `/joint_states`：

```
❌  gazebo_...launch.py           → gz_ros2_control 提供 controller_manager
    moveit.launch.py (fake)      → franka_hardware 又提供一套
                                    同名控制器加载两次 → 报错
```

### 目标结构

```
move_group ──FollowJointTrajectory──→ controller_manager（在 Gazebo 里）
                                          └→ gz_ros2_control → Gazebo 物理
Gazebo ──/joint_states、/tf──→ move_group
```

### 当前差距

`franka_gazebo_controllers.yaml` 里**没有** `fr3_arm_controller`。而 MoveIt 的 `fr3_controllers.yaml` 要求存在一个名为 `fr3_arm_controller` 的 `FollowJointTrajectory` 接口。

需要在这个文件里补一段（照抄 `franka_fr3_moveit_config/config/fr3_ros_controllers.yaml` 的定义）：

```yaml
controller_manager:
  ros__parameters:
    fr3_arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

fr3_arm_controller:
  ros__parameters:
    command_interfaces: [effort]
    state_interfaces: [position, velocity]
    joints: [fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4,
             fr3_joint5, fr3_joint6, fr3_joint7]
    gains:
      fr3_joint1: { p: 600., d: 30. }
      fr3_joint2: { p: 600., d: 30. }
      fr3_joint3: { p: 600., d: 30. }
      fr3_joint4: { p: 600., d: 30. }
      fr3_joint5: { p: 250., d: 10. }
      fr3_joint6: { p: 150., d: 10. }
      fr3_joint7: { p: 50.,  d: 5.  }
```

### 待做清单

1. 在 `franka_gazebo_controllers.yaml` 增加 `fr3_arm_controller`
2. 让 Gazebo 启动后 spawner 拉起它
3. 单独起 `move_group`（不启动 `franka_hardware`）
4. RViz 里 `Plan` → `Execute`，观察 Gazebo 中机械臂跟随

> 改的是 `franka_ros2_ws/src` 下的源码，改完需要重新 `colcon build`。

## 自检

容器内执行：

```bash
cd /workspace
bash scripts/smoke_test.sh
```

覆盖：ROS 2 / colcon、MoveIt 与 Gazebo 关键包、发布订阅、Gazebo 物理服务器、Python 分析库。

## 常用命令

```bash
docker compose build                                    # 改 Dockerfile 后重建镜像
docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp robotics bash
docker images                                           # 查看镜像
docker ps -a                                            # 查看容器

ros2 pkg prefix <包名>                                   # 包被解析到哪
ros2 control list_controllers                           # 控制器状态
ros2 topic hz /joint_states                             # 关节状态频率
ros2 action list | grep follow_joint_trajectory          # MoveIt 轨迹接口
```

工作空间重新编译（容器内）：

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/franka_ros2_ws
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## 常见问题

完整的问题排查记录（含根因分析与源码证据）见 [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md)。下面是高频问题的速查版。

**`Package 'franka_gazebo_bringup' not found`**
没有编译该包，或没有 source `install/setup.bash`。

**`Package 'franka_description' not found`**
只 source 了 `/opt/ros/jazzy/setup.bash`，漏了工作空间那条。

**RViz / Gazebo 窗口灰色或空白**
WSLg 图形会话异常。在 Windows PowerShell 执行 `wsl --shutdown` 后重开。

**图形很慢**
`compose.yaml` 里 `LIBGL_ALWAYS_SOFTWARE: "1"` 走 Mesa 软件渲染。课程/仿真规模可用，帧率低于 GPU。

**容器退出后不见了**
正常。启动命令带 `--rm`。镜像和 `/workspace` 挂载目录不受影响。

## 目录结构

```text
robotics/
├── Dockerfile
├── compose.yaml
├── README.md
├── docs/
│   └── TROUBLESHOOTING.md         # 故障与排查记录（现象 / 根因 / 证据 / 验证）
├── scripts/
│   ├── smoke_test.sh              # 环境自检
│   ├── fr3_inverse_kinematics.py  # 独立 MDH + 数值 IK（用于交叉验证 MoveIt）
│   └── fr3_dh_frames.py           # 从 URDF 实时计算 DH 坐标系并发布 MarkerArray
└── franka_ros2_ws/
    ├── src/                       # Franka 官方源码 v3.6.0
    │   ├── franka_fr3_moveit_config/    # MoveIt 配置与 moveit.launch.py
    │   └── franka_gazebo/
    │       ├── franka_gazebo_bringup/   # Gazebo launch、世界、gz URDF
    │       └── franka_gazebo_hardware/  # gz_ros2_control 硬件插件
    ├── build/
    ├── install/
    └── log/
```

## 保留的两个数学工具

这两个脚本不参与仿真主链路，但有独立价值：

- `scripts/fr3_inverse_kinematics.py` —— 自己实现的 MDH + 阻尼最小二乘 IK。可以用它算出的末端位姿去**校验 MoveIt 的 IK 结果**，两者独立实现能对上就说明都对。
- `scripts/fr3_dh_frames.py` —— 从活的 URDF 关节轴实时求 DH 坐标系并发布 `MarkerArray`，可在 RViz 中叠加显示，用于检查模型几何与 DH 参数是否一致。

运行方式（容器内，已 source 工作空间）：

```bash
python3 /workspace/scripts/fr3_dh_frames.py
```
