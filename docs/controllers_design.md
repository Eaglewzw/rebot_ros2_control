# 控制器架构设计（`rebot_controllers`）

## 1. 硬件命令接口与 NaN 安全语义

每个关节导出完整的达妙 MIT 五元组命令接口。当某接口为 `NaN`（未被写入或控制器停用）时，硬件层自动回退到安全默认值；`ReBotSystemHardware::perform_command_mode_switch()` 会在任意控制器停用时将释放的接口统一复位为 `NaN`，保证切换无力矩突跳：

| 接口 | 含义 | `NaN` 回退语义 |
| :--- | :--- | :--- |
| `<joint>/position` | 目标位置 `p_des` (rad / m) | 保持当前测量位置 |
| `<joint>/velocity` | 目标速度 `v_des` (rad/s) | `0` |
| `<joint>/kp` | 位置刚度 `[0, 500]` | URDF 默认 `kp` |
| `<joint>/kd` | 速度阻尼 `[0, 5]` | URDF 默认 `kd` |
| `<joint>/effort` | 前馈力矩 `t_ff` (N·m) | `0` |

硬件 `write()` 统一执行关节空间位置、速度、力矩及 `kp/kd` 软限位钳位。

---

## 2. 控制器清单

以下 5 个自定义臂部控制器均占用 `joint1 ~ joint6` 完整 MIT 五元组，彼此互斥（同一时刻仅可激活 1 个），与常驻的 `joint_state_broadcaster`、`gripper_controller` 兼容，也可随时切换至官方 `joint_trajectory_controller`：

| 控制器 | 基类 | 输入接口 | 控制律与特性 |
| :--- | :--- | :--- | :--- |
| `MitTrajectoryController`（默认） | `ControllerInterface` | Action `~/follow_joint_trajectory` | 五次 Hermite 样条（缺加速度/速度时自动降级三次/线性）+ KDL 重力前馈 `g(q)` + 路径/目标容差校验，直接对接 MoveIt 2 |
| `GravityCompensationController` | `ControllerInterface` | 无（内部 KDL `g(q)`） | `kp=0, kd=kd_damping, t_ff=clamp(s·g(q))`，用于零重力拖动示教；实时发布 `~/gravity_torques` |
| `JointImpedanceController` | `ChainableControllerInterface` | 参考接口 `<ctrl>/<joint>/position` 或 Topic `~/reference` | 支持 `onboard`（电机板载 MIT 闭环 + 重力前馈，推荐）与 `software`（100 Hz 软件力矩闭环）双模式 |
| `TeleopStreamController` | `ControllerInterface` | Topic `~/commands` (`Float64MultiArray`) | 双积分速度/加速度限幅平滑；指令超时后锁存当前位置并提升 `kd` 阻尼保护 |
| `MitJointController` | `ControllerInterface` | Topic `~/commands` (`rebot_msgs/MitJointCommand`) | 达妙 MIT 五元组直通，适合底层测试与自定义外环 |

> **重力前馈（KDL）**：基于 `kdl_parser` + `KDL::ChainDynParam::JntToGravity`，默认链为 `base_link -> gripper_link`（计入夹爪本体质量），并支持通过 `payload_mass` / `payload_com` 参数补偿额外末端负载。

---

## 3. 实时与安全约定

- **零分配实时环**：`update()` 内无动态内存分配与锁阻塞；非 RT 回调通过 `realtime_tools::RealtimeBuffer` 传递指令，状态发布使用 `RealtimePublisher`，参数热更新使用 `generate_parameter_library`。
- **平滑切入/切出**：`on_activate()` 读取当前关节状态初始化参考值防止跳变；`on_deactivate()` 与硬件 `perform_command_mode_switch()` 双重保障释放接口复位为 `NaN`。
