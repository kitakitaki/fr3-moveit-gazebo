# 故障与排查记录

记录项目里**实际遇到过并确认原因**的问题。重点记录诊断路径，而不只是答案。

## 排查原则

按层排查，不要跳层。每层都有独立的验证方法：

```text
① 图形层   RViz / Gazebo 能不能画出来        → 窗口是否出现、模型是否可见
② 规划层   MoveIt 能不能算出轨迹              → Plan 是否出橙色预览
③ 控制层   控制器是否激活、能否收到轨迹        → ros2 control list_controllers
④ 硬件层   硬件插件是否响应、状态是否回传      → ros2 topic echo /joint_states
```

常见误区：**把①的画面当成④的成功**。RViz 里的轨迹动画是显示层自己播放的，与实际执行无关。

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

### 状态

已修复，**待最终验证**。

### 后续影响（阶段 C 必读）

接 Gazebo 时用的是 `gz_ros2_control/GazeboSimSystem` 和
`franka_gazebo_hardware/FrankaGazeboHardwareInterface`，那是**真实物理仿真**，
`effort` 命令是有效的。所以两套控制器配置要分开维护，不能混用。

---

## 新增记录的模板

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
```

> 判断一条记录是否合格的标准：**三个月后的你能不能照着它复现并修复**。
