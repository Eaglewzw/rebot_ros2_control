# reBot ROS 2 Control

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green.svg)](LICENSE)
[![ros2_control](https://img.shields.io/badge/framework-ros2__control-orange)](https://control.ros.org/)

基于官方 `ros2_control` 的 **Seeed Studio reBot Arm B601-DM**（6-DOF 达妙电机机械臂 + 平行夹爪）驱动与控制栈，支持 **SocketCAN（如 PCAN-USB）** 与 **USB-CAN 串口桥**、Mock 仿真、MoveIt 2、自检、零重力示教、阻抗控制和遥操作。

## 仓库结构

```text
rebot_msgs/           自定义消息（MitJointCommand）
rebot_description/    URDF / Xacro 模型、STL 网格、RViz 与预览 Launch
rebot_hardware/       达妙 CAN 协议、SocketCAN / 串口桥驱动与 ros2_control 硬件插件
rebot_controllers/    MIT 轨迹、零重力、阻抗、遥操作、直通控制器及单测
rebot_bringup/        顶层启动、控制器参数与七电机自检脚本
rebot_moveit_config/  MoveIt 2 配置与 Demo Launch
```

## 安装与编译

支持 **Ubuntu 22.04 + ROS 2 Humble** / **Ubuntu 24.04 + ROS 2 Jazzy**：

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/rebot_ws/src && cd ~/rebot_ws/src
git clone https://github.com/Eaglewzw/rebot_ros2_control.git

cd ~/rebot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

运行单元测试：`colcon test --event-handlers console_direct+ && colcon test-result --verbose`

## 硬件准备（真机）

- **SocketCAN（PCAN-USB / CANable 等）**：启动 `can0` 至 1 Mbps
  ```bash
  sudo ip link set can0 up type can bitrate 1000000
  ```
- **达妙 USB-CAN 串口桥（`/dev/ttyACM0`）**：配置串口权限
  ```bash
  sudo usermod -aG dialout $USER   # 重新登录后生效
  sudo apt remove brltty           # 避免占用 ttyACM
  ```

> ⚠️ **安全提示**：真机运行前请固定底座、清空工作区、确保实体急停可用，并关闭其他占用 CAN/串口的进程（如 `motorbridge-gateway`）。

## 快速开始

### 1. URDF 模型预览 / Mock 仿真
```bash
# 仅预览 URDF 模型
ros2 launch rebot_description view_robot.launch.py

# Mock 控制栈
ros2 launch rebot_bringup bringup.launch.py

# Mock MoveIt 2
ros2 launch rebot_moveit_config demo.launch.py
```

### 2. 真机启动（以 SocketCAN `can0` 为例；串口桥替换为 `serial_port:=/dev/ttyACM0`）
```bash
# 基础控制栈
ros2 launch rebot_bringup bringup.launch.py \
  use_mock_hardware:=false can_interface:=can0

# 七电机顺序自检（首次建议 move_duration:=3.0）
ros2 launch rebot_bringup self_test.launch.py \
  use_mock_hardware:=false can_interface:=can0 move_duration:=3.0

# MoveIt 2 规划与执行（先 Plan 确认安全再 Execute）
ros2 launch rebot_moveit_config demo.launch.py \
  use_mock_hardware:=false can_interface:=can0 use_rviz:=true
```

### 3. 在线切换控制器
```bash
# 查看状态（joint_state_broadcaster / mit_trajectory_controller / gripper_controller 应为 active）
ros2 control list_controllers

# 切换至零重力拖动示教
ros2 control switch_controllers \
  --deactivate mit_trajectory_controller \
  --activate gravity_compensation_controller
```

## 文档

- [控制器架构设计](docs/controllers_design.md)
- [达妙电机协议与映射表](docs/damiao_protocol_notes.md)

## License

[Apache License 2.0](LICENSE)
