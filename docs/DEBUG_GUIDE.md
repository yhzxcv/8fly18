# 8fly 飞控 + 机械臂 调试指南

> 适用分支：`feature/arm-softserial` (软串口方案)

---

## 1. 硬件清单

| 数量 | 硬件 | 用途 |
|------|------|------|
| 2 | Arduino Mega2560 | FC飞控板 + Arm机械臂板 |
| 1 | MPU6050 | FC姿态传感器 |
| 1 | T265 (接树莓派) | FC定位 (Serial1) |
| 1 | RC接收机 (≥4CH) | 遥控器输入 |
| 1 | 四轴机架 + 4电调 + 4电机 | 飞行平台 |
| 8 | PWM舵机 | 机械臂 (4/Arm × 2) |
| 2 | 压力传感器 (FSR) | 机械臂末端 |
| 1 | 涵道风扇 (ESC) | 机械臂吸附 |
| 1 | USB-TTL模块 (可选) | 抓取串口数据调试 |
| N | 杜邦线 | 接线 |

---

## 2. 完整接线

### 2.1 FC Mega2560

```
引脚      方向      外设
────────────────────────────────────
10 (CH1)  ←INPUT    RC接收机 Roll
11 (CH2)  ←INPUT    RC接收机 Pitch
12 (CH3)  ←INPUT    RC接收机 Throttle
13 (CH4)  ←INPUT    RC接收机 Yaw

30        →OUTPUT   电机 RU
31        →OUTPUT   电机 RD
32        →OUTPUT   电机 LU
33        →OUTPUT   电机 LD

TX0  (0)  →         USB串口 (调试, 921600)
RX0  (0)  ←

TX1 (18)  ←→        树莓派/T265 (Serial1, 115200)
RX1 (19)

TX2 (17)  ←→        MTF02光流 (Serial2, 115200) [保留不接也可]
RX2 (16)

TX3 (14)  ←→        UWB模块 (Serial3, 921600)   [保留不接也可]
RX3 (15)

TX  (A9/63)→         Arm板 RX1 (软串口)
RX  (A8/62)←         Arm板 TX1 (软串口)

GND       ───       Arm板 GND
```

### 2.2 Arm Mega2560

```
引脚      方向      外设
────────────────────────────────────
TX0  (0)  →         USB串口 (调试, 115200)
RX0  (0)  ←

TX1 (18)  →         FC板 pin A8/62 (软串口 RX)
RX1 (19)  ←         FC板 pin A9/63 (软串口 TX)

4         →          舵机 Arm1-J1
5         →          舵机 Arm1-J2
6         →          舵机 Arm1-J3
7         →          舵机 Arm1-J4
10        →          舵机 Arm2-J1
11        →          舵机 Arm2-J2
12        →          舵机 Arm2-J3
13        →          舵机 Arm2-J4

3         →          涵道风扇 ESC

A0        ←INPUT     FSR压力传感器 #1
A1        ←INPUT     FSR压力传感器 #2

GND       ───       FC板 GND
```

> **注意：** 舵机和ESC需要独立供电（电池），**不要从Mega2560的5V引脚取电**。

---

## 3. 分阶段调试 (由简到繁)

### 阶段 0：环境准备

```bash
# 确认分支
git checkout feature/arm-softserial

# 确认文件齐全
ls arm_*.ino arm_*.h arm_*.cpp
# 应看到: arm_main.ino, arm_config.h, arm_protocol.h, arm_protocol.cpp

ls arm_comm.h arm_comm.cpp
# 应看到: arm_comm.h, arm_comm.cpp
```

### 阶段 1：Arm 板独立调试 (USB 串口)

**目标：** 确认机械臂本身能正常工作。

**步骤：**

1. 只给 Arm Mega2560 上电（USB + 舵机电池）
2. 上传 `arm_main.ino`（连同 `arm_config.h`、`arm_protocol.h`、`arm_protocol.cpp`）
3. 打开 Arduino IDE 串口监视器 (115200 baud)
4. 应该看到：
   ```
   Fan ESC initialized.
   Arms ready. FC on Serial1, debug on Serial.
   t=test s=solve w=auto i=init
   ```
5. 逐项测试交互命令：

```
命令   预期行为
──────────────────────────────────
i      所有舵机归零，打印 "Initialize complete."
t      进入测试模式，选 1 或 2
  → 输入 3 个角度，舵机移动到目标位置
s      进入解算模式，选 1 或 2
  → 输入 3 个坐标 (x y z)，逆解后移动
w      进入工作模式
  → 按 s 启动自动序列 (抬起→下压→风扇→循环)
  → 按 p 暂停，按 q 退出
```

6. **关键验收：**
   - 所有 8 个舵机能动
   - 风扇能开关（注意安全！）
   - FSR 读数正常 (每 500ms 打印一次 A0/A1)
   - 正/逆运动学解算正确

**常见问题：**

| 现象 | 原因 | 解决 |
|------|------|------|
| 舵机不动 | 舵机供电不足 | 检查舵机电池电压 (5~7.4V) |
| 舵机抖动/发热 | 角度超限/堵转 | 检查 CALIB 值、ANGLE_MIN/MAX |
| 风扇不转 | ESC 未校准 | 上电前给 ESC 单独校准 |
| FSR 读数异常 | 阈值不合适 | 观察串口打印的 ADC 值，调整 `fsr_threshold` |
| 逆解无解 | 目标点不在工作空间 | 减小 D (xy距离)，目标点应小于 L3+L4 |

---

### 阶段 2：FC ↔ Arm 通信验证 (最简单消息)

**目标：** 确认两个板子之间的串口通信正常。

**步骤：**

1. 只接 **通信线和 GND**，不接舵机、不接电机
   ```
   FC pin 51 ──→ Arm RX1 (pin 19)
   FC pin 50 ──← Arm TX1 (pin 18)
   FC GND  ────  Arm GND
   ```

2. 两个板子都通过 USB 连接电脑，打开两个串口监视器：
   - FC: COMx, 921600 baud
   - Arm: COMy, 115200 baud

3. 上传 `8fly18.ino` 到 FC，上传 `arm_main.ino` 到 Arm

4. **预期现象：**
   - FC 启动后进入 PROTECT 状态，串口打印 `Ready! System in PROTECT mode.`
   - 接着 FC 会尝试发送 HOME 命令给 Arm
   - Arm 串口打印 `[FC] HOME`
   - Arm 收到 HOME 后舵机归零（如果接了的话），移动完成后回复 DONE
   - FC 串口（上一条打印 `[ARM] Send HOME` 后）不会刷屏
   - Arm 每 200ms 自动发送 STATUS 给 FC

5. **手动验证：** 在 Arm 串口监视器输入 `t` → `1` → `30 30 30`，观察舵机运动。FC 侧串口可以看到 STATUS 上报中 angles 变化。

**验收标准：**
- FC 发送 HOME → Arm 收到 `[FC] HOME` 并执行
- Arm 回复 DONE → FC 解除 busy 状态
- FC 不出现 `WARNING: Command timeout!`

**常见问题：**

| 现象 | 原因 | 解决 |
|------|------|------|
| Arm 无 `[FC]` 输出 | 线序错误 | 确认 FC TX(51)→Arm RX(19)，共 GND |
| 乱码 | 波特率不匹配 | 确认两边都是 115200 |
| 持续 Timeout | 响应帧未收到 | 检查 FC RX(50)←Arm TX(18) 是否通 |
| armSerial 收不到数据 | SoftwareSerial 引脚不支持中断 | Mega2560 pin 50/51 支持，确认没选错 |
| 握手成功一次后超时 | 命令去重逻辑卡住 | 检查 RSP_DONE 是否被正确解析 |

---

### 阶段 3：FC 独立飞行调试 (不加机械臂)

**目标：** 确认 FC 代码改动（加了 arm_comm）不影响飞行功能。

**步骤：**

1. 暂时拔掉 FC→Arm 的通信线（避免 armSerial 阻塞超时）
2. FC 按正常飞行配置接线：MPU6050 + RC接收机 + 电调电机 + T265(RPi)
3. 上传 `8fly18.ino`
4. **静态测试 (不装桨！)：**
   - 上电解锁：CH2<1100, CH3>1900, CH0<1100, CH1<1100 保持 0.5s
   - 进入 INIT，串口打印 `UNLOCKED: Entering INIT`
   - 推油门 >1150，进入 FLY
   - 推 CH3>1900，进入 HOLD_POSITION（锁存 T265 位置）
   - 拉油门 <1100，回 PROTECT

5. **串口输出正常节奏：**
   ```
   roll,pitch,yaw,PWM1,PWM2,PWM3,PWM4
   ```
   每 50Hz 打印一行（约 20ms 一行）

6. 注意观察：`arm_process_response()` 调用不会阻塞主循环（因为没有线连着，armSerial.available() 始终返回 0）

**验收标准：**
- 所有原有功能正常（解锁、校准、起飞、定高定点）
- 200Hz / 100Hz / 50Hz 任务时序不受影响
- 串口输出节奏正常，无停顿

---

### 阶段 4：全套联调 (装桨前，桌上测试)

**目标：** FC + Arm 全系统跑通，验证自动触发逻辑。

**步骤：**

1. 接好全部线（含 FC→Arm 通信线）
2. **不装桨！不接舵机电池！** 先用串口观察逻辑
3. FC 上电 → 进入 PROTECT
4. 解锁 → INIT → 推油门 FLY → 推 CH3 HOLD_POSITION
5. 观察 FC 串口：
   ```
   [ARM] Send HOME       ← PROTECT/INIT 时发送
   [ARM] ACK received    ← Arm 回复
   ...
   [ARM] Send AUTO_START ← HOLD_POSITION 稳定 3 秒后
   ```
6. 观察 Arm 串口：
   ```
   [FC] HOME
   [FC] AUTO_START
   [AUTO] State 0: Lift up, fan off
   [AUTO] State 1: Pre-position
   [AUTO] State 2: Press, fan on
   [AUTO] State 3: Retract
   ```

7. 可以用串口监视器发 `t` 命令给 Arm 板手动控制，确认两种输入源 (USB+FC) 互不干扰。

**验收标准：**
- PROTECT → 自动发 HOME，舵机归零
- HOLD_POSITION 稳定 3s → 自动发 AUTO_START，执行完整 4 步序列
- 序列完成后 Arm 循环继续（或回 IDLE 等待下次触发）
- FLY 返回 → 不发任何命令

---

### 阶段 5：装桨 + 舵机上电 (实飞)

**目标：** 实际飞行中触发机械臂。

**步骤：**

1. **安全第一：** 第一次飞行不带机械臂负载，仅观察 FC→Arm 通信时序
2. 带上机械臂负载飞行时，确认：
   - 重心偏移已通过 `FF_ROLL` / `FF_PITCH` 补偿
   - 机械臂在飞行中保持归零收紧状态（不展开、不挡桨）
3. 悬停后进入 HOLD_POSITION
4. 等待自动触发，观察机械臂动作
5. 随时准备：**拉油门最低 → 立即回 PROTECT → 机械臂急停**

**安全注意：**
- 飞行中机械臂必须归零收紧
- 不要在机械臂展开时起飞
- 首飞建议在室内、有防护网的环境

---

## 4. 调试工具

### 4.1 串口监视器

- **FC:** 921600 baud → 看飞行数据 + arm 命令日志
- **Arm:** 115200 baud → 看 arm 状态 + FC 指令日志

### 4.2 USB-TTL 嗅探 (推荐)

在 FC pin51 和 Arm pin19 之间并联一个 USB-TTL：
```
FC TX(A9/63) ──┬── Arm RX(19)
               └── USB-TTL RX
              
FC RX(A8/62) ──┬── Arm TX(18)
               └── USB-TTL TX (选接)
```
用 115200 baud 打开，可以抓到所有 FC→Arm 的原始二进制帧，方便排查协议问题。

### 4.3 关键变量的串口打印

**FC 侧调试 (在 50Hz 任务或 debugPrint 中添加)：**
```cpp
Serial.print("arm_busy:"); Serial.print(arm_is_busy());
Serial.print(" arm_moving:"); Serial.print(arm_state.moving);
Serial.print(" arm_fsr:"); Serial.print(arm_state.fsr[0]);
Serial.print(","); Serial.println(arm_state.fsr[1]);
```

**Arm 侧调试 (已有 Serial 打印)：**
- 所有 `[FC]` 开头的行是 FC 发来的命令
- 所有 `[AUTO]` 开头的行是自动工作序列的步骤
- FSR 读数每 500ms 自动打印

---

## 5. 协议帧速查

```
下行 (FC → Arm):
  0x01 HOME         → 归零
  0x02 MOVE_JOINT   → [arm_num:1B][a1~a4:4×float]  共 17 字节负载
  0x03 MOVE_POSE    → [arm_num:1B][x:float][y:float][z:float] 共 13 字节
  0x04 FAN_CTRL     → [throttle:uint16]             共 2 字节
  0x05 AUTO_START   → 无负载
  0x06 STOP         → 无负载

上行 (Arm → FC):
  0x80 ACK          → 无负载
  0x81 STATUS       → [moving:1B][auto:1B][fan:2B][fsr:2B][arm1_angles:4B][arm2_angles:4B]
  0x82 DONE         → 无负载
  0x83 ERROR        → [err_code:1B]

帧格式: AA 55 [CMD] [LEN] [PAYLOAD] [XOR_CHK]
```

## 6. 快速排障流程图

```
问题: Arm 不响应 FC 命令
  │
  ├─ Arm 串口监视器有 "[FC]" 输出吗？
  │   ├─ NO  → 检查 FC→Arm 的 TX 线 (FC 51 → Arm 19) + GND
  │   │        用 USB-TTL 确认 FC pin51 有数据输出
  │   └─ YES → 继续
  │
  ├─ Arm 串口有 "Move done" / ACK 吗？
  │   ├─ NO  → 舵机配置问题: 检查 CALIB 值、舵机供电
  │   │        可能是逆解无解 (IK no solution)
  │   └─ YES → 继续
  │
  ├─ FC 串口有 "Timeout" 吗？
  │   ├─ YES → 检查 Arm→FC 的 RX 线 (Arm 18 → FC 50)
  │   │        用示波器/逻辑分析仪确认 Arm TX 有输出
  │   │        确认 armSerial 引脚定义正确
  │   └─ NO  → 通信正常！
  │
  └─ FC 反复发同一个命令？
      └─ 命令去重依赖 arm_is_busy()，确认 RSP_DONE 被正确解析
```

---

## 7. 参数调优

| 参数 | 位置 | 默认值 | 说明 |
|------|------|--------|------|
| `ARM_SOFTSERIAL_BAUD` | arm_comm.h | 115200 | 通信波特率 |
| `CMD_TIMEOUT_MS` | arm_comm.cpp | 5000 | 命令超时 (ms) |
| `SPEED_US_PER_SEC` | arm_config.h | 400 | 舵机移动速度 |
| `UPDATE_PERIOD_MS` | arm_config.h | 10 | 舵机更新周期 |
| `state_counter > 150` | 8fly18.ino 决策逻辑 | 150 (3秒) | HOLD后触发延时 |
