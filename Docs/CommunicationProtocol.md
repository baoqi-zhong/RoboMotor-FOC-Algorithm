# RoboMotor-FOC 双向通信协议文档

本文档定义 `RoboMotor-FOC-Algorithm` 算法库与上位机/主控之间的双向通信协议，覆盖 CAN 短帧信道与 USB CDC / 串口变长流式信道。

---

## 1. 协议概述

### 1.1 信道能力分级

通信接口按传输能力分为两类，共用同一套命令编号 `cmd_id` 与数据体格式：

| 能力类型 | 适用物理层 | 电机寻址方式 | 支持的 `cmd_id` 范围 | 单包最大数据体长度 | 典型用途 |
| :--- | :--- | :--- | :--- | :---: | :--- |
| `CanShortFrame` | Classic CAN | CAN ID 偏移（`baseId + motorId`） | `0x00 ~ 0x0F` (4-bit) | 7 Bytes（含 Byte 0 的 `cmd_id` 共 8 Bytes） | 实时控制命令、精简遥测反馈 |
| `VariableLength` | USB CDC / UART | 数据段首字节 `data[0]` | `0x0000 ~ 0xFFFF` (16-bit) | 502 Bytes（含 `data[0]` 共 503 Bytes） | 控制命令、精简遥测、后续校准流与参数读写 |

说明：
- `cmd_id` 的 `0x0000 ~ 0x000F` 区间预留给 CAN 兼容的短帧指令。
- CAN 与 USB CDC / 串口的数据段首字节分别为 `cmd_id`（CAN）与 `motorId`（CDC），从 Byte `1` 开始的命令/反馈数据体在两种信道上逐字节完全一致。
- 若向 `CanShortFrame` 通道发送 `cmd_id > 0x000F`、数据体长度 `> 7 Bytes` 或 `motorId` 越界的数据包，接口在发送前直接返回对应错误码（`UnsupportedCmdId` / `PayloadTooLarge` / `InvalidMotorId`）并丢弃该次发送请求。

### 1.2 基础约定

- 字节序：所有多字节整型（`uint16_t`、`int16_t`）及单精度浮点数（IEEE-754 `float`）均采用小端序（Little-Endian，低字节在前）。
- 分层职责：算法库（`RoboMotor-FOC-Algorithm`）仅面向单电机设计，不感知多电机拓扑；单板多电机共用同一 USB CDC / 串口或 CAN 总线时的多路复用与 `motorId` 分发均由用户层完成（如 E84TriFOC 用户层的 `MultiMotorStreamMux` 与按电机独立的 `CanCommInterface` 实例）。
- 电机编号 `motorId`：单板多电机场景下有效单播范围为 `0 ~ 14`（`0x0 ~ 0xE`，如 E84TriFOC 使用 `0`、`1`、`2`）；广播目标在多电机 CDC 复用层中表示为 `0xFF`，在 CAN 上映射为 CAN ID 偏移 `0x0F`。
- 断连保护与上电默认状态：超时计时统一位于 `Control::Motor` 的 1 kHz 全局输入端（默认 200 ms）。开启超时保护时，电机上电默认处于断连 `Disabled` 状态（不启动 Gate Driver，状态灯熄灭），直至任一有效接口收到控制输入；此后若超过 200 ms 未收到任何新控制输入或心跳，自动切回 `Disabled`。运行期切换/重绑通信接口或切换校准模式时自动重置超时计数器。若需用户代码直接控制（不依赖 CAN / 串口），将 `controlInputTimeoutMs` 设为 `0` 即可关闭超时并允许上电直接启动。
- 双信道优先级与校准模式仲裁：每个电机最多独立绑定 1 个短包接口（`CanShortFrame`）与 1 个长包流式接口（`VariableLength`），支持运行期动态注册/切换/解绑。长包接口优先级高于短包接口：
  - 正常模式下，若已绑定短包接口，则由短包接口收发控制与精简遥测，同时长包接口持续监听校准模式切换命令；若未绑定短包接口，则由长包接口直接承担正常控制与遥测。
  - 长包接口收到 `CalibrationMode(1)` 后，目标电机切入校准模式（先安全切至 `Disabled`），短包接口立即停止接收控制与发送反馈，全部收发切换至长包接口。
  - 长包接口收到 `CalibrationMode(0)`（或运行期解绑长包接口）后退出校准模式（先安全切至 `Disabled`），恢复短包接口正常通信。
- 序列号：发送与接收各自独立维护 1 Byte `seq`（0 ~ 255 循环递增），用于检测丢包，不影响指令解析。

---

## 2. 传输层帧格式

### 2.1 CAN 短帧格式（`CanCommInterface`）

Classic CAN 使用标准 11-bit CAN ID 区分目标/来源电机，CAN 载荷 Byte `0` 存放 `cmd_id`，Byte `1..7` 存放命令或反馈数据体：

| 方向 | CAN ID 映射规则 | 有效 `motorId` 偏移 | DLC 范围 | CAN Data 格式 |
| :--- | :--- | :--- | :---: | :--- |
| 上位机 -> 下位机 (RX) | `rxBaseId + offset` | `0x0 ~ 0xE` 对应电机 `0 ~ 14`；`0xF` 为广播 | `1 ~ 8` | `[0]: cmd_id`，`[1..7]: body` |
| 下位机 -> 上位机 (TX) | `txBaseId + offset` | `0x0 ~ 0xE` 对应电机 `0 ~ 14`；`0xF` 为广播 | `1 ~ 8` | `[0]: cmd_id`，`[1..7]: body` |

CAN 载荷逐字节布局（总长 `1 + M` Bytes，`0 <= M <= 7`）：

| CAN Data Index | 长度 (Bytes) | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | `cmd_id` | 命令 ID，范围 `0x00 ~ 0x0F` |
| `1 .. M` | `M` | `uint8_t[M]` | `body` | 命令/反馈数据体（`M = 0` 时无此段） |

例如：配置 `rxBaseId = 0x100`、`txBaseId = 0x200` 时：
- 向 Motor 0 发送速度控制命令（`cmd_id = 0x03`）：CAN ID = `0x100`，DLC = `6`，`Data[0] = 0x03`，`Data[1..5]` 为速度控制数据体。
- 向 Motor 2 发送速度控制命令（`cmd_id = 0x03`）：CAN ID = `0x102`，DLC = `6`，`Data[0] = 0x03`，`Data[1..5]` 为速度控制数据体。
- 向全部电机广播停机（`cmd_id = 0x01`）：CAN ID = `0x10F`，DLC = `1`，`Data[0] = 0x01`。
- 接收 Motor 1 的精简遥测反馈（`cmd_id = 0x08`）：CAN ID = `0x201`，DLC = `8`，`Data[0] = 0x08`，`Data[1..7]` 为遥测数据体。

### 2.2 USB CDC / 串口变长帧格式（`StreamCommInterface`）

流式信道采用 `SOF + 4B 包头校验 + cmd_id + data(motorId + body) + CRC16 包尾` 的变长帧结构，总帧长 = `9 + data_length` Bytes（当 `data_length >= 1` 时，`data_length = 1 + M`）。

| Frame Byte Index | 长度 (Bytes) | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | `SOF` | 帧起始标志，固定为 `0xA5` |
| `1..2` | 2 | `uint16_t` | `data_length` | `data` 段总字节长度 `N`（小端序，`0 <= N <= 503`） |
| `3` | 1 | `uint8_t` | `seq` | 包序号，发送端每发一包自增 1（溢出回绕） |
| `4` | 1 | `uint8_t` | `crc8` | 对 Byte `0..3`（共 4 Bytes 包头）计算的 CRC8 校验值 |
| `5..6` | 2 | `uint16_t` | `cmd_id` | 命令 ID / 包类型（小端序） |
| `7` (`data[0]`) | 1 | `uint8_t` | `motor_id` | 目标/来源电机 ID（`0 ~ 14` 或 `0xFF` 广播；`N = 0` 时默认广播） |
| `8 .. 6+N` (`data[1..N-1]`) | `N - 1` | `uint8_t[N-1]` | `body` | 命令/反馈数据体，与 CAN 的 `Data[1..M]` 逐字节一致 |
| `7+N .. 8+N` | 2 | `uint16_t` | `crc16` | 对 Byte `0 .. 6+N`（整包不含 CRC16 自身）计算的 CRC16 校验值（小端序） |

流式接收与重同步规则：
- 下位机维护 1024 Bytes 静态环形接收缓冲区与 512 Bytes 静态拼包缓冲区（无动态内存分配）。
- 解码时要求缓冲区可读字节数至少达到 5 Bytes（包头含 CRC8）才开始查找 `0xA5`。
- 找到 `0xA5` 后先校验前 5 Bytes 的 CRC8，再检查 `9 + data_length <= 512`。
- 等待缓冲区凑齐 `9 + data_length` Bytes 后，拷贝至连续缓冲区并校验整包 CRC16。
- 若 CRC8 失败、长度非法或 CRC16 失败，仅向前丢弃 1 Byte（当前 `0xA5`），从下一字节继续搜索，实现丢包与截断帧后的快速重同步。

### 2.3 CRC 校验算法

与 RoboMaster 裁判系统附录 CRC 算法完全兼容（见 `Utils/CRC.hpp` / `Utils/CRC.cpp`）：

| 算法 | 生成多项式 | 反射多项式 | 初始值 | 输出异或 | 字节序 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| CRC8 | $x^8 + x^5 + x^4 + 1$ | `0x8C` | `0xFF` | `0x00` | 单字节 |
| CRC16 | $x^{16} + x^{12} + x^5 + 1$ | `0x8408` | `0xFFFF` | `0x0000` | 小端序（低字节在 `length - 2`） |

---

## 3. 命令 ID (`cmd_id`) 总表

| `cmd_id` | 名称 | 方向 | `body` 长度 (Bytes) | CAN DLC / CDC `data_length` | 支持信道 | 说明 |
| :--- | :--- | :--- | :---: | :---: | :--- | :--- |
| `0x0000` | `Heartbeat` | 上位机 -> 下位机 | 0 | 1（CDC 允许 0） | CAN / CDC | 心跳保活，刷新 200 ms 断连计时 |
| `0x0001` | `ControlDisable` | 上位机 -> 下位机 | 0 | 1 | CAN / CDC | 主动关闭电机进入 `Disabled` 状态 |
| `0x0002` | `ControlTorque` | 上位机 -> 下位机 | 5 或 7 | 6 或 8 | CAN / CDC | 力矩控制（电流/电压转矩模式） |
| `0x0003` | `ControlSpeed` | 上位机 -> 下位机 | 5 | 6 | CAN / CDC | 速度闭环控制 |
| `0x0004` | `ControlPosition` | 上位机 -> 下位机 | 5 | 6 | CAN / CDC | 位置闭环控制 |
| `0x0005` | `ControlOpenLoopVolt` | 上位机 -> 下位机 | 6 | 7 | CAN / CDC | 开环定角度电压控制 |
| `0x0006` | `ControlOpenLoopSpd` | 上位机 -> 下位机 | 6 | 7 | CAN / CDC | 开环匀速旋转电压控制 |
| `0x0007` | `ControlDirectDuty` | 上位机 -> 下位机 | 6 | 7 | CAN / CDC | 三相直接占空比控制 |
| `0x0008` | `FeedbackTelemetry` | 下位机 -> 上位机 | 7 | 8 | CAN / CDC | 精简版电机遥测反馈 |
| `0x0009` | `CommandAck` | 下位机 -> 上位机 | 4 | 5 | CAN / CDC | 命令应答帧 |
| `0x000A ~ 0x000F` | 预留 | - | `<= 7` | `<= 8` | CAN / CDC | 预留给后续 CAN 短帧命令 |
| `0x0010` | `CalibrationMode` | 上位机 -> 下位机 | 1 | 2 | 仅 CDC / UART | 进入/退出校准模式（返回 `CommandAck`） |
| `0x0011` | `FeedbackCalibration` | 下位机 -> 上位机 | 36 | 37 | 仅 CDC / UART | 校准模式下的 1 kHz 完整实时反馈流 |
| `0x0012` | `ConfigRead` | 双向 | 请求 0 / 响应 197 | 请求 1 / 响应 198 | 仅 CDC / UART | 读取当前生效的 `CalibrationBlob`（失败返回 `CommandAck`） |
| `0x0013` | `ConfigWrite` | 上位机 -> 下位机 | 197 | 198 | 仅 CDC / UART | 校验并暂存 `CalibrationBlob` 至 RAM（返回 `CommandAck`） |
| `0x0014` | `ConfigApply` | 上位机 -> 下位机 | 0 或 197 | 1 或 198 | 仅 CDC / UART | 仅在 `Disabled` 态原子应用暂存或随帧下发的配置（返回 `CommandAck`） |
| `0x0015` | `ConfigSaveFlash` | 上位机 -> 下位机 | 0 | 1 | 仅 CDC / UART | 仅在 `Disabled` 态将当前生效配置写入非易失存储并回读校验（返回 `CommandAck`） |

---

## 4. 下行控制命令载荷定义（上位机 -> 下位机）

所有控制命令均为绝对目标值（幂等），重复发送不会产生累加副作用。

下表中的 `Byte Index` 统一对应 CAN 的 `Data[]` 索引以及 CDC 帧中 `data[]` 的索引：
- Byte `0`：CAN 信道中为 `cmd_id`；CDC 信道中为 `motorId`（`0 ~ 14` 或 `0xFF`）。
- Byte `1..7`：CAN 与 CDC 逐字节完全一致的命令数据体 `body`。

### 4.1 `0x0000` Heartbeat（心跳保活）

仅刷新对应电机（或广播全部电机）的 200 ms 通信超时计时器，不改变电机当前使能状态和目标值。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x00`（电机由 CAN ID 指定）；CDC 填目标 `motorId`（`0xFF` 或 `data_length = 0` 表示全部电机） |

### 4.2 `0x0001` ControlDisable（主动关闭电机）

刷新对应电机通信计时，并将 `MotionControllerInput.enable` 置为 `false`，立即关闭 Gate Driver 并进入 `Disabled` 状态。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x01`（`rxBaseId + 0x0F` 表示广播关闭全部电机）；CDC 填目标 `motorId`（`0xFF` 表示全部电机） |

### 4.3 `0x0002` ControlTorque（力矩控制）

切入 `TorqueControl` 模式并使能电机。支持总长 6 Bytes（默认 `targetId = 0`）或 8 Bytes。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x02`；CDC 填目标 `motorId` |
| `1` | 1 | `uint8_t` | `torqueMode` | `0`: `CurrentTorqueControl`；非 `0`: `VoltageTorqueControl` |
| `2..5` | 4 | `float` | `targetIq` | 目标 q 轴电流（单位 A，小端序） |
| `6..7` | 2 | `int16_t` | `targetId_mA` | 可选字段（总长 >= 8 Bytes 时生效）。目标 d 轴电流，单位 mA（`targetId = value * 0.001f` A） |

### 4.4 `0x0003` ControlSpeed（速度闭环控制）

切入 `SpeedToTorqueControl` 模式并使能电机。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x03`；CDC 填目标 `motorId` |
| `1` | 1 | `uint8_t` | `torqueMode` | `0`: `CurrentTorqueControl`；非 `0`: `VoltageTorqueControl` |
| `2..5` | 4 | `float` | `targetVelocity` | 输出轴目标角速度，单位 rad/s（小端序） |

### 4.5 `0x0004` ControlPosition（位置闭环控制）

切入位置闭环模式并使能电机。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x04`；CDC 填目标 `motorId` |
| `1` | 1 | `uint8_t` | `flags` | 模式标志位，详见下表 |
| `2..5` | 4 | `float` | `targetPosition` | 输出轴目标绝对角度，单位 rad（小端序） |

`flags`（Byte `1`）位定义：

| Bit | 掩码 | 说明 |
| :--- | :--- | :--- |
| `Bit 0` | `0x01` | `0`: `PositionSpeedToTorqueControl`（串级位置-速度-力矩）；`1`: `PositionToTorqueControl`（位置-力矩） |
| `Bit 1` | `0x02` | `0`: `CurrentTorqueControl`；`1`: `VoltageTorqueControl` |
| `Bit 2..7` | `0xFC` | 保留，置 0 |

### 4.6 `0x0005` ControlOpenLoopVolt（开环定角度电压控制）

切入 `OpenLoopVoltageControl` 模式并使能电机，用于对齐或开环六态测试。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x05`；CDC 填目标 `motorId` |
| `1..2` | 2 | `uint16_t` | `targetElectricAngleQ16` | 目标电角度，Q16 无符号格式（`0 ~ 65535` 对应 `0 ~ 2π`） |
| `3..4` | 2 | `int16_t` | `targetUd_mV` | 目标 d 轴电压，单位 mV（`targetUd = value * 0.001f` V） |
| `5..6` | 2 | `int16_t` | `targetUq_mV` | 目标 q 轴电压，单位 mV（`targetUq = value * 0.001f` V） |

### 4.7 `0x0006` ControlOpenLoopSpd（开环速度电压控制）

切入 `SpeedToOpenLoopVoltageControl` 模式并使能电机（`targetUq` 固定为 `0.0f`），用于编码器与霍尔开环匀速扫掠采样。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x06`；CDC 填目标 `motorId` |
| `1..4` | 4 | `float` | `targetVelocity` | 输出轴目标角速度，单位 rad/s（小端序） |
| `5..6` | 2 | `int16_t` | `targetUd_mV` | 目标 d 轴励磁电压，单位 mV（`targetUd = value * 0.001f` V） |

### 4.8 `0x0007` ControlDirectDuty（三相直接占空比控制）

切入 `DirectDutyCycle` 模式并使能电机。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 填 `0x07`；CDC 填目标 `motorId` |
| `1..2` | 2 | `uint16_t` | `dutyA_q16` | A 相占空比（`dutyA = value / 65535.0f`，范围 `0.0 ~ 1.0`） |
| `3..4` | 2 | `uint16_t` | `dutyB_q16` | B 相占空比（`dutyB = value / 65535.0f`，范围 `0.0 ~ 1.0`） |
| `5..6` | 2 | `uint16_t` | `dutyC_q16` | C 相占空比（`dutyC = value / 65535.0f`，范围 `0.0 ~ 1.0`） |

### 4.9 `0x0010` CalibrationMode（校准模式切换，仅长包流式信道）

仅允许通过 USB CDC / 串口等 `VariableLength` 信道发送。切换瞬间会自动向目标电机下发一次 `Disabled` 以避免跨信道残留指令，并返回 `CommandAck`（`0x0009`）。

| CDC `data` Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | `motorId` | 目标电机 ID（`0 ~ 14`），`0xFF` 表示广播全部绑定该长包信道的电机 |
| `1` | 1 | `uint8_t` | `enter` | `1`: 进入校准模式（停止 CAN 短包收发，切至长包）；`0`: 退出校准模式（恢复短包） |

### 4.10 `0x0012 ~ 0x0015` 校准参数读写与落盘（仅长包流式信道）

所有校准配置读写命令均操作同一套定长 197 Bytes 的 `Control::CalibrationBlob` 二进制结构（小端序、紧凑无填充，见下表）。下位机收到上述扩展命令时会刷新 200 ms 通信超时计时，避免配置期间触发断连或 Demo 运动抢占。

`CalibrationBlob`（197 Bytes）字节布局：

| Blob Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0..1` | 2 | `uint8_t[2]` | `magic` | 固定 `'B'` (`0x42`), `'Q'` (`0x51`) |
| `2` | 1 | `uint8_t` | `enableCompensation` | 64 点编码器补偿开关（`0` 或 `1`） |
| `3..4` | 2 | `uint16_t` | `electricAngleZeroOffsetQ16` | 电角度零偏（Q16） |
| `5..8` | 4 | `float` | `shaftAngleZeroOffset` | 输出轴零偏（Q16 单位 float） |
| `9..136` | 128 | `int16_t[64]` | `encoderCompensationTable` | 64 点编码器非线性误差补偿表（Q16） |
| `137..140` | 4 | `float` | `sinCosRawAOffset` | 霍尔 Sin/Cos 通道 A 零偏 |
| `141..144` | 4 | `float` | `sinCosRawBOffset` | 霍尔 Sin/Cos 通道 B 零偏 |
| `145..160` | 16 | `float[4]` | `sinCosInverseGain` | 2x2 行主序逆增益矩阵 |
| `161..166` | 6 | `uint16_t[3]` | `iaOffset, ibOffset, icOffset` | 三相电流 ADC 初始零偏 |
| `167..178` | 12 | `float[3]` | `iaGain, ibGain, icGain` | 三相电流 ADC 增益 |
| `179..182` | 4 | `float` | `vbusGain` | 母线电压 ADC 增益 |
| `183..186` | 4 | `float` | `phaseResistance` | 相电阻（Ohm） |
| `187..190` | 4 | `float` | `phaseInductance` | 相电感（H） |
| `191..194` | 4 | `float` | `kv` | 电机 KV（RPM/V） |
| `195..196` | 2 | `uint16_t` | `crc16` | RoboMaster CRC16，覆盖 Blob Byte `0..194` |

各命令交互流程：

- `0x0012` `ConfigRead`：
  - 请求（上位机 -> 下位机）：`data = [motorId]`（`data_length = 1`，无需电机处于 `Disabled`）。
  - 正常响应（下位机 -> 上位机）：`cmd_id = 0x0012`，`data = [motorId][CalibrationBlob:197B]`（`data_length = 198`）。
  - 异常响应：`CommandAck`（`0x0009`）。
- `0x0013` `ConfigWrite`：
  - 请求（上位机 -> 下位机）：`data = [motorId][CalibrationBlob:197B]`（`data_length = 198`）。
  - 行为：校验长度、Magic、CRC16 与参数范围，通过后暂存到该电机的 RAM 缓存，不立即修改运行态参数。
  - 响应：`CommandAck`（`0x0009`）。
- `0x0014` `ConfigApply`：
  - 请求（上位机 -> 下位机）：`data = [motorId]`（`data_length = 1`，应用 `ConfigWrite` 暂存的配置）或 `data = [motorId][CalibrationBlob:197B]`（`data_length = 198`，直接校验并应用）。
  - 安全限制：仅在目标电机处于 `MotorState::Disabled` 时允许应用，否则返回 `MotorNotDisabled`（`0x05`）；应用过程在临界区内原子完成，仅覆盖校准字段，保留极对数、减速比、频率、PID 与保护阈值。
  - 响应：`CommandAck`（`0x0009`）。
- `0x0015` `ConfigSaveFlash`：
  - 请求（上位机 -> 下位机）：`data = [motorId]`（`data_length = 1`）。
  - 安全限制：仅在目标电机处于 `MotorState::Disabled` 时允许落盘，否则返回 `MotorNotDisabled`（`0x05`）。下位机序列化当前生效配置写入该电机非易失槽位（E84TriFOC 为 RRAM `m33_calib_nvm + motorId * 256`）并回读比对校验。
  - 响应：`CommandAck`（`0x0009`）。

---

## 5. 上行反馈载荷定义（下位机 -> 上位机）

### 5.1 `0x0008` FeedbackTelemetry（精简遥测反馈，总长 8 Bytes）

由 `TelemetryFeedbackSnapshot` 压缩编码生成。在 CAN 上 `Data[0] = 0x08`（电机由 CAN ID `txBaseId + motorId` 指定），在 CDC 上 `data[0] = motorId`（命令由帧头 `cmd_id = 0x0008` 指定），Byte `1..7` 逐字节完全一致。

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 固定为 `0x08`；CDC 为来源电机 `motorId` |
| `1` | 1 | `uint8_t` | `state_error` | 高 3 bit (`Bit 5..7`): `MotorState`；低 5 bit (`Bit 0..4`): 精简故障掩码 |
| `2..3` | 2 | `int16_t` | `measuredIq_mA` | 1 kHz 均值 q 轴电流，单位 mA（1 mA/LSB，饱和范围 `-32.768 ~ +32.767` A） |
| `4..5` | 2 | `uint16_t` | `Q16_encoder` | 滤波后的编码器位置低 16 位（接收端用 `int16_t(curr - prev)` 累加解缠绕） |
| `6..7` | 2 | `int16_t` | `velocity_cRadS` | 1 kHz 均值输出轴角速度，单位 0.01 rad/s（饱和范围 `-327.68 ~ +327.67` rad/s） |

`state_error`（Byte `1`）位定义：

| Bit | 掩码 | 标志名 | 说明 |
| :--- | :--- | :--- | :--- |
| `Bit 0` | `0x01` | `overUnderVoltage` | 母线过压或欠压 |
| `Bit 1` | `0x02` | `overCurrent` | 相电流过流 |
| `Bit 2` | `0x04` | `currentSensor` | 电流采样异常（三相电流和异常等） |
| `Bit 3` | `0x08` | `initTimeout` | 启动超时（`adcCalibrationTimeout` 或 `gateDriverInitTimeout`） |
| `Bit 4` | `0x10` | `gateDriver` | Gate Driver 硬件故障引脚触发 |
| `Bit 5..7` | `0xE0` | `state` | `MotorState` 枚举值，解码方式：`(byte1 >> 5) & 0x07` |

`MotorState` 枚举值：

| 值 | 状态名 | 说明 |
| :---: | :--- | :--- |
| `0` | `Stop` | 停机 / 故障保护停机（等待恢复） |
| `1` | `ADCCalibrating` | 启动前 ADC 零偏稳定性校准中 |
| `2` | `GateDriverIniting` | Gate Driver 初始化中 |
| `3` | `ChargingBootCap` | 自举电容充电中 |
| `4` | `Running` | 正常运行中 |
| `5` | `Disabled` | 用户主动关闭或 200 ms 通信丢失保护停机 |

### 5.2 `0x0009` CommandAck（命令应答帧，总长 5 Bytes）

| Byte Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | CAN: `cmd_id` / CDC: `motorId` | CAN 固定为 `0x09`；CDC 为来源电机 `motorId` |
| `1..2` | 2 | `uint16_t` | `ackedCmdId` | 被应答的命令 `cmd_id`（小端序） |
| `3` | 1 | `uint8_t` | `ackedSeq` | 被应答包的 `seq` |
| `4` | 1 | `uint8_t` | `errorCode` | 执行状态码（`CommandAckError`，见下表） |

`CommandAckError`（Byte `4`）错误码定义：

| 值 | 枚举名 | 说明 |
| :---: | :--- | :--- |
| `0x00` | `Ok` | 执行成功 |
| `0x01` | `InvalidPayload` | 载荷长度不符或参数非法 |
| `0x02` | `InvalidMagic` | `CalibrationBlob` Magic 不匹配（非 `"BQ"`） |
| `0x03` | `InvalidCrc` | `CalibrationBlob` 内部 CRC16 校验失败 |
| `0x04` | `InvalidParameter` | 校准参数超范围（NaN/Inf、增益为 0、矩阵奇异等） |
| `0x05` | `MotorNotDisabled` | 拒绝执行：电机未处于 `Disabled` 状态 |
| `0x06` | `NoStagedConfig` | `ConfigApply` 空载荷调用前尚未通过 `ConfigWrite` 暂存有效配置 |
| `0x07` | `StorageError` | 非易失存储（RRAM/Flash）读写或回读校验失败 |
| `0x08` | `UnsupportedCommand` | 未支持的扩展命令 ID |

### 5.3 `0x0011` FeedbackCalibration（校准模式 1 kHz 实时反馈流，总长 37 Bytes，仅长包流式信道）

电机处于 `CalibrationMode` 且通信在线时，下位机以 1 kHz 频率通过长包信道上发未滤波的实时传感与状态数据，供上位机完成电流增益/相电阻标定、霍尔 Sin/Cos 椭圆拟合与电角度零偏标定：

| CDC `data` Index | 长度 | 数据类型 | 字段名 | 说明 |
| :--- | :---: | :--- | :--- | :--- |
| `0` | 1 | `uint8_t` | `motorId` | 来源电机 ID |
| `1` | 1 | `uint8_t` | `state_error` | 与 `0x0008` Byte 1 定义一致（高 3 bit 状态，低 5 bit 故障） |
| `2` | 1 | `uint8_t` | `flags` | `Bit 0`: `motorReady`（`Running` 且无故障时为 `1`） |
| `3..4` | 2 | `uint16_t` | `rawHallA` | 霍尔 A 通道原始 ADC 值 |
| `5..6` | 2 | `uint16_t` | `rawHallB` | 霍尔 B 通道原始 ADC 值 |
| `7..8` | 2 | `uint16_t` | `Q16_rawEncoder` | 未反向、未补偿的 Q16 原始编码器角 |
| `9..10` | 2 | `uint16_t` | `Q16_encoder` | 经方向与补偿处理后的 Q16 编码器角 |
| `11..12` | 2 | `uint16_t` | `Q16_electricAngle` | Q16 电角度 |
| `13..16` | 4 | `float` | `measuredIA` | A 相瞬时测量电流（A） |
| `17..20` | 4 | `float` | `measuredIB` | B 相瞬时测量电流（A） |
| `21..24` | 4 | `float` | `measuredIC` | C 相瞬时测量电流（A） |
| `25..28` | 4 | `float` | `measuredVbus` | 母线瞬时电压（V） |
| `29..32` | 4 | `float` | `RAD_accumulatedShaftAngle` | 累计输出轴角度（rad） |
| `33..36` | 4 | `float` | `RAD_shaftAngularVelocity` | 输出轴瞬时角速度（rad/s） |

---

## 6. 帧封装示例

以向 Motor 1（`motorId = 1`）发送速度控制命令 `targetVelocity = 10.0f rad/s`（电流转矩闭环，`cmd_id = 0x0003`，`seq = 0x01`）为例。`10.0f` 的 IEEE-754 小端表示为 `00 00 20 41`，数据体 `body`（5 Bytes）为 `00 00 00 20 41`。

### 6.1 CAN 信道示例（假设 `rxBaseId = 0x100`）

- CAN ID = `0x100 + 1 = 0x101`，DLC = `6`

| CAN Data Index | 值 (Hex) | 说明 |
| :--- | :--- | :--- |
| `0` | `0x03` | `cmd_id = 0x03` (`ControlSpeed`) |
| `1` | `0x00` | `torqueMode = CurrentTorqueControl` |
| `2..5` | `0x00 0x00 0x20 0x41` | `targetVelocity = 10.0f` (rad/s) |

### 6.2 USB CDC / 串口变长信道示例（总长 `9 + 6 = 15 Bytes`）

| Frame Byte Index | 值 (Hex) | 说明 |
| :--- | :--- | :--- |
| `0` | `0xA5` | `SOF` |
| `1..2` | `0x06 0x00` | `data_length = 6`（`1B motorId + 5B body`） |
| `3` | `0x01` | `seq = 1` |
| `4` | `CRC8(0..3)` | 4 字节包头 CRC8 |
| `5..6` | `0x03 0x00` | `cmd_id = 0x0003` (`ControlSpeed`) |
| `7` (`data[0]`) | `0x01` | `motorId = 1` |
| `8` (`data[1]`) | `0x00` | `torqueMode = CurrentTorqueControl` |
| `9..12` (`data[2..5]`) | `0x00 0x00 0x20 0x41` | `targetVelocity = 10.0f` (rad/s) |
| `13..14` | `CRC16(0..12)` | 整包小端序 CRC16 |
