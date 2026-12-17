# 达妙电机协议与关节映射（reBot Arm B601-DM）

## 1. 关节-电机映射表

| 关节 | 电机型号 | CAN ID | 反馈 ID (MasterID) | 关节限位 (rad / m) | 默认 MIT `kp` / `kd` | 说明 |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `joint1` | DM-J4340P | `0x01` | `0x11` | `[-2.80, 2.80]` | `120.0 / 5.0` | 基座旋转 |
| `joint2` | DM-J4340P | `0x02` | `0x12` | `[-3.14, 0.00]` | `120.0 / 5.0` | `axis: 0 0 -1` |
| `joint3` | DM-J4340P | `0x03` | `0x13` | `[-3.14, 0.00]` | `120.0 / 5.0` | 肘部 |
| `joint4` | DM-J4310 | `0x04` | `0x14` | `[-1.87, 1.57]` | `18.0 / 5.0` | 腕部 1 |
| `joint5` | DM-J4310 | `0x05` | `0x15` | `[-1.57, 1.57]` | `18.0 / 3.0` | 腕部 2 |
| `joint6` | DM-J4310 | `0x06` | `0x16` | `[-3.14, 3.14]` | `18.0 / 3.0` | 腕部旋转 |
| `gripper_joint1` | DM-J4310 | `0x07` | `0x17` | `[0.00, 0.0715]` | `8.0 / 1.0` | 传动比 `-69.93 rad/m`（`gripper_joint2` mimic） |

> MasterID 约定为 `CAN_ID + 0x10`（禁止设为 `0x00`）。

---

## 2. 电机 MIT 定点编解码范围（禁止混用）

| 型号 | `P_MAX` (rad) | `V_MAX` (rad/s) | `T_MAX` (N·m) | 减速比 | 额定 / 峰值扭矩 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| DM-J4310 | `12.5` | `30.0` | `10.0` | 10:1 | 3 / 7 N·m |
| DM-J4340P | `12.5` | `10.0` | `28.0` | 40:1 | 9 / 27 N·m |

两型号 `kp` 范围均为 `[0, 500]`（12 bit），`kd` 范围均为 `[0, 5]`（12 bit）。板载控制律：
$$\tau = k_p (p_{\text{des}} - \theta) + k_d (v_{\text{des}} - \dot{\theta}) + t_{\text{ff}}$$

---

## 3. CAN 帧格式（1 Mbps 标准 11-bit 帧，DLC = 8）

- **MIT 控制帧（ID = `CAN_ID`）**：`p_des(16b) | v_des(12b) | kp(12b) | kd(12b) | t_ff(12b)`
- **管理帧（ID = `CAN_ID`）**：
  - 使能：`FF FF FF FF FF FF FF FC`
  - 失能：`FF FF FF FF FF FF FF FD`
  - 保存零点：`FF FF FF FF FF FF FF FE`
- **寄存器写帧（ID = `0x7FF`）**：`[CAN_ID, 0x00, 0x55, reg_id, value_32LE]`
  - 激活时自动写入：`RID_CTRL_MODE (10) = 1`（MIT 模式）、`RID_TIMEOUT (9) = 10000`（500 ms CAN 断连自动失能）。
- **反馈帧（ID = `MasterID`，一问一答）**：
  `D[0] = (ERR << 4) | (CAN_ID & 0x0F)`，`D[1..5] = POS(16b) | VEL(12b) | T(12b)`，`D[6] = T_MOS (℃)`，`D[7] = T_Rotor (℃)`。
  - 故障码 `ERR >= 0x8`：`8` 过压 / `9` 欠压 / `A` 过流 / `B` MOS 过温 / `C` 线圈过温 / `D` 通信丢失 / `E` 过载。

---

## 4. 传输后端（`CanTransport`）

- **SocketCAN（`SocketCanTransport`）**：直接读写 Linux `PF_CAN / CAN_RAW` 原始 8 字节 CAN 帧（适配 PCAN-USB / CANable 等，1 Mbps）。
- **达妙 USB-CAN 串口桥（`SerialCanBridge`）**：`/dev/ttyACM* @ 921600`，主机→桥 30 字节定长帧（`0x55 0xAA ...`），桥→主机 16 字节定长帧（`0xAA 0x11 ... 0x55`）。
