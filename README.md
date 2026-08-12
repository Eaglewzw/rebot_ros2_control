# reBot ROS2 Control

[![ROS2](https://img.shields.io/badge/ROS2-Humble%20%7C%20Jazzy-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green.svg)](LICENSE)

基于 `ros2_control` 的 Seeed reBot Arm B601-DM 控制框架，支持达妙电机真机、
Mock hardware、MoveIt 2、自检、重力补偿和遥操作。

## 工程结构

```text
rebot_hardware/       达妙电机硬件接口
rebot_controllers/    MIT、轨迹、阻抗、重力补偿及遥操作控制器
rebot_bringup/        启动与自检
rebot_moveit_config/  MoveIt 2 配置
rebot_description/    URDF、xacro 和模型
rebot_msgs/           自定义消息
```

## 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 基础启动

```bash
# Mock hardware
ros2 launch rebot_bringup bringup.launch.py

# 真机
ros2 launch rebot_bringup bringup.launch.py \
  use_mock_hardware:=false serial_port:=/dev/ttyACM0
```

## 机械臂自检

运行前固定机械臂、清空工作区并确保实体急停可用。自检会从物理姿态
`[0, 0.8, 0.8, 0, 0, 0]` 依次测试六个关节和夹爪，完成后回到全零位。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rebot_bringup self_test.launch.py \
  use_mock_hardware:=false \
  serial_port:=/dev/ttyACM0 \
  move_duration:=3.0
```

`move_duration` 越小运动越快，建议真机按 `3.0 -> 2.5 -> 2.0` 逐步调整。

## MoveIt 真机测试

MoveIt launch 已包含硬件、控制器、`move_group` 和 RViz。启动前关闭其他
`bringup` 或自检进程，避免多个进程争用串口。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rebot_moveit_config demo.launch.py \
  use_mock_hardware:=false \
  serial_port:=/dev/ttyACM0 \
  use_rviz:=true
```

在 RViz 的 `MotionPlanning` 面板选择 `arm`，设置小幅目标后先执行 `Plan`，确认轨迹
安全再执行 `Execute`。`home` 状态为 `[0, -1.57, -1.57, 0, 0, 0]`，不是全零位。

检查控制器：

```bash
ros2 control list_controllers
```

`joint_state_broadcaster`、`mit_trajectory_controller` 和 `gripper_controller`
应为 `active`。

## 串口权限

```bash
sudo usermod -aG dialout $USER  # 重新登录后生效
sudo apt remove brltty          # 避免占用 ttyACM
```

## License

[Apache 2.0](LICENSE)
