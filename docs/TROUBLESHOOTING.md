# 故障与排查记录

本文件记录项目中实际遇到过并确认原因的问题。**记录诊断路径，而不只是答案**——下次遇到相似现象时可以照着走。

## 排查原则

按层排查，不要跳层。每层都有独立的验证方法：

```text
① 图形层   RViz / Gazebo 能不能画出来      → 窗口是否出现、模型是否可见
② 规划层   MoveIt 能不能算出轨迹            → Plan 是否出橙色预览
③ 控制层   控制器是否激活、能否收到轨迹      → ros2 control list_controllers
④ 硬件层   硬件插件是否响应、状态是否回传    → ros2 topic echo /joint_states
```

常见误区：**把①的画面当成④的成功**。RViz 里的轨迹动画是显示层自己播放的，与实际执行无关。

## 索引

| 编号 | 现象 | 状态 |
|---|---|---|
| [BUG-001](#bug-001plan-成功但-execute-后机械臂不动) | Plan 成功，Execute 后实体机械臂不动 | 已修复（待验证） |
| [BUG-002](#bug-002franka_gazebo_bringup-包找不到) | `Package 'franka_gazebo_bringup' not found` | 已修复 |
| [BUG-003](#bug-003-ros-2-找不到工作空间里的包) | `Package 'franka_description' not found` | 已解释 |
| [BUG-004](#bug-004rviz--gazebo-窗口灰白) | RViz / Gazebo 窗口灰色或空白 | 已解释 |
| [BUG-005](#bug-005容器退出后消失与文件属主异常) | 退出容器后容器消失 / 文件属主变 root | 已解释 |

---

## BUG-001：Plan 成功但 Execute 后机械臂不动

### 现象

- RViz 里 `Plan` 成功，出现橙色（目标预览）和白色（当前状态）两个机械臂
- 点 `Execute` 后，**半透明的机械臂**沿轨迹移动到橙色位置
- 但**白色实体机械臂**停在初始位置，执行结束后也不动

### 环境

```bash
ros2 launch franka_fr3_moveit_config moveit.launch.py \
  robot_ip:=dont-care use_fake_hardware:=true
```

### 根因

`use_fake_hardware:=true` 使用的硬件插件是 **`mock_components/GenericSystem`**，
它把命令值**按同名接口**复制成状态值。而 `fr3_arm_controller` 配置的命令接口是
`effort`，状态接口是 `position` / `velocity`——**名字对不上，状态永远不会更新**。

### 证据

**① 假硬件的真实身份**（`franka_hardware/ros2_control/franka_arm_hardware_plugins.xacro`）：

```xml
<xacro:macro name="franka_mock_hardware_plugin" params="fake_sensor_commands:=false">
  <plugin>mock_components/GenericSystem</plugin>
  ...
</xacro:macro>
```

**② 接口全集**（`franka_hardware/ros2_control/franka_ros2_control_macros.xacro`）：
每个关节导出 `position` / `velocity` / `effort` 三种命令接口，状态为 `position` / `velocity` / `effort`。

**③ 镜像机制**（`ros2_control/hardware_interface/src/mock_components/generic_system.cpp`，`read()`）：

```cpp
// 对每个 state 接口：若存在同名 command 接口，直接镜像
if (has_command(full_interface_name)) {
  mirror_command_to_state(full_interface_name, joint_state.get()->get_data_type());
}
// mirror_command_to_state 内部：set_state(name, get_command(name))
```

**④ 控制模式只认三种**（同文件，`perform_command_mode_switch`）：

```cpp
if (key == ...HW_IF_POSITION)      joint_control_mode_[i] = POSITION_INTERFACE_INDEX;
if (key == ...HW_IF_VELOCITY)      joint_control_mode_[i] = VELOCITY_INTERFACE_INDEX;
if (key == ...HW_IF_ACCELERATION)  joint_control_mode_[i] = ACCELERATION_INTERFACE_INDEX;
```

→ `effort` 既不能走镜像，也不能走 `calculate_dynamics`，**开 dynamics 也救不了**。

**⑤ 现场验证**：

```bash
ros2 control list_hardware_interfaces
# 症状：.../effort [claimed]，.../position [unclaimed]
```

### 修复

`franka_fr3_moveit_config/config/fr3_ros_controllers.yaml`：

```yaml
fr3_arm_controller:
  ros__parameters:
    command_interfaces:
      - position        # 原为 effort
    state_interfaces:
      - position
      - velocity
```

`gains` 保留为注释，接真机时改回 `effort` 并启用。

> `install/` 下该文件是软链接指向 `src/`，改完**不需要重新 `colcon build`**，直接重启 launch 即可。

### 验证

1. `ros2 control list_hardware_interfaces` → `position` 变成 `[claimed]`
2. 终端 1 出现 `Command interface configuration: position`
3. RViz 里 Execute → **白色实体**移动到橙色位置，最终重合

### 相关文件

- `franka_hardware/ros2_control/franka_arm_hardware_plugins.xacro`
- `franka_hardware/ros2_control/franka_ros2_control_macros.xacro`
- `ros2_control/hardware_interface/src/mock_components/generic_system.cpp`
- `franka_fr3_moveit_config/config/fr3_ros_controllers.yaml`

### 后续影响（阶段 C 必读）

接 Gazebo 时用的是 `gz_ros2_control/GazeboSimSystem` 和
`franka_gazebo_hardware/FrankaGazeboHardwareInterface`，那是**真实物理仿真**，
`effort` 命令是有效的。所以两套控制器配置要分开维护，不能混用。

---

## BUG-002：`franka_gazebo_bringup` 包找不到

### 现象

```text
Package 'franka_gazebo_bringup' not found
```

但该包在 `src/franka_gazebo/franka_gazebo_bringup` 里明明存在。

### 根因

上一次构建时被显式排除：

```text
colcon build ... --packages-ignore ... franka_gazebo_bringup ...
```

记录的日志：`franka_ros2_ws/log/latest_build/logger_all.log`

### 修复

```bash
cd /workspace/franka_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --executor sequential \
  --packages-select franka_gazebo_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

### 验证

```bash
source /workspace/franka_ros2_ws/install/setup.bash
ros2 pkg prefix franka_gazebo_bringup
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py --show-args
```

### 经验

`install/` 里有包 ≠ 源码里所有包都编译过。**判断依据永远是 `install/<包名>` 是否存在**，
而不是 `src/<包名>` 是否存在。

---

## BUG-003：ROS 2 找不到工作空间里的包

### 现象

```text
Package 'franka_description' not found
```

### 根因

ROS 2 没有全局包注册表，靠 `AMENT_PREFIX_PATH` 逐目录查找。
只 `source /opt/ros/jazzy/setup.bash` 的话，工作空间路径不在搜索范围内。

### 修复

```bash
source /opt/ros/jazzy/setup.bash
source /workspace/franka_ros2_ws/install/setup.bash
```

顺序不能反：第二条会 extend 第一条。

### 验证

```bash
ros2 pkg prefix franka_description
# 期望：/workspace/franka_ros2_ws/install/franka_description
```

### 经验

环境变量属于**进程**，不属于磁盘。每开一个新 shell / 新容器都要重新 source。

---

## BUG-004：RViz / Gazebo 窗口灰白

### 现象

窗口能弹出，但内容全灰、空白，或一直不刷新。

### 根因

WSLg 图形会话异常，与 ROS / 机器人模型无关。

### 修复

Windows PowerShell：

```powershell
wsl --shutdown
```

然后重新打开 WSL / VS Code，重启 launch。

### 经验

判断顺序：先确认 `rviz2` 能单独启动并显示，再怀疑模型或 URDF。
本项目使用 `LIBGL_ALWAYS_SOFTWARE=1` 走 Mesa 软件渲染，帧率低于 GPU 属正常现象。

---

## BUG-005：容器退出后消失与文件属主异常

### 现象

- `exit` 之后 `docker ps -a` 看不到容器
- 或者：容器内创建的文件在宿主机上属主是 `root`，VS Code 无法保存

### 根因

- 前者：启动命令带 `--rm`，容器是一次性的
- 后者：容器内进程的 uid 与宿主机用户不一致，bind mount 不改变文件属主

### 修复

```bash
docker compose run --rm \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  robotics bash
```

### 经验

- 容器删除**不影响**镜像和挂载目录（`/workspace`）
- 容器内 `apt install` 的东西随容器一起消失，长期依赖要写进 `Dockerfile`

---

## 新增记录模板

```markdown
## BUG-XXX：<一句话现象>

### 现象
（贴实际报错或画面描述，越具体越好）

### 环境
（启动命令、镜像版本、是否 fake hardware）

### 根因
（一句话说清机制，而不是"改了就对了"）

### 证据
（日志片段 / 源码行号 / 命令输出）

### 修复
（改了哪个文件、哪一行）

### 验证
（怎么确认真的修好了）

### 相关文件
```

> 判断一条记录是否合格的唯一标准：**三个月后的你能不能照着它复现并修复**。
