# MiniLoong 技术文档

本文档描述青龙 Mini 资料包的**系统架构、通信协议、控制与硬件实现、策略接口、仿真系统及开发约定**。操作步骤见 [USAGE.md](USAGE.md)。

---

## 目录

1. [总体架构](#1-总体架构)
2. [代码仓库结构](#2-代码仓库结构)
3. [共享内存通信协议](#3-共享内存通信协议)
4. [运动控制（control）](#4-运动控制control)
5. [硬件抽象层（hardware）](#5-硬件抽象层hardware)
6. [上位接口（interface）](#6-上位接口interface)
7. [配置文件索引](#7-配置文件索引)
8. [构建系统](#8-构建系统)
9. [开发约定与已知问题](#9-开发约定与已知问题)
10. [机械与电气资料](#10-机械与电气资料)

---

## 1. 总体架构

系统分为三层，进程间通过 UDP 与共享内存通信：

```
       遥控器 / 上位机 / 导航
                │ UDP
┌───────────────▼────────────────┐
│ omni-rob-lab-interface         │  UDP 收发 / SDK 数据桥接
│ navigation_task_tinker_usbcan  │
└───────────────┬────────────────┘
                │ UDP（或直连遥控/上位机）
┌───────────────▼────────────────┐
│ omni-rob-lab-control           │  步态调度 / VMC / ONNX 推理
│ control_task_arm_usbcan        │  输出关节位置/速度/力矩目标
└───────────────┬────────────────┘
                │ 共享内存 MEM_SPI（0x0001）
                │ ← IMU / 关节反馈   下发指令 →
┌───────────────▼────────────────┐
│ omni-rob-lab-hardware          │  CAN 驱动 / 传感器 / 共享内存
│ hardware_task_tinker_usbcan_o  │  仿真时由 MuJoCo 线程替代
└───────────────┬────────────────┘
                │ SocketCAN ×4（can0~can3，1 Mbps）
       电机驱动板 / IMU / 遥控接收机 / 灵巧手
```

设计要点：

- **控制与硬件解耦**：两侧只依赖 `inc/spi_node.h` 中的共享内存结构体；
- **仿真即替换底层**：`-DSIM=ON` 时 hardware 用 MuJoCo 线程替换 `Thread_CAN`，control 代码不变；
- **策略即数据**：新步态以 `.onnx` 形式加载，支持运行时热重载。

---

## 2. 代码仓库结构

### 2.1 omni-rob-lab-control

```
src/            主程序入口、共享内存通信
gait_src/       步态控制（含各机型 rl_*.cpp 策略实现）
math_src/       数学工具
vmc_src/        VMC 虚拟模型控制、硬件接口（locomotion_sfm.cpp 等）
rbdl_src/       RBDL 刚体动力学（urdf / model / common_utils）
inc/            SPI 通信结构体（spi_node.h）
vmc_inc/        VMC 基础结构体、机型宏（base_struct.h）
math_inc/       数学库头文件
loong_ctrl/     核心控制逻辑（rl/onnx.h 推理封装；third_party/ 三方库）
loong_utility/  工具函数（日志 Quill、Eigen3）
eigen/          Eigen 线性代数库
qpOASES/        二次规划求解器
yaml-cpp/       YAML 解析
sim_test/       仿真资源（Param / Onnx / urdf，按机型分目录）
```

### 2.2 omni-rob-lab-hardware

```
src/            主程序（main, global_config, common, sys_timer）
drivers/        驱动层（spi, serial, audio）
inc/            公共头文件（base_struct, spi_node, imu_cmd, global_config）
motors/
├── BLDC/       MIT（达妙 DM / 灵足 LZ）、ECOS（EC）、维泰
├── Hand/       LinkerHand O6（SocketCAN）
├── Servo/      飞特串口舵机 FT_SERVO
├── Gripper/    RS485 夹爪 + Gripper_sdk
└── *.cpp       SocketCAN 线程、电机数据转换
sensors/        IMU（微雪 / 超核 / Forsense RS232）
remote/         遥控（USB 手柄、2.4G Simple RC）
sim_test/
├── common/     公共仿真代码（mujoco_sim_thread / sim_feedback / sim_control）
├── Mini/       Mini 仿真（10DOF，含 Robot/xmls/mini.xml、mini_full.xml）
├── MiniFull/   MiniFull 仿真（20DOF，复用 Mini 模型资产）
└── ...         其它机型目录
```

### 2.3 omni-rob-lab-interface

```
src/    main.cpp / comm.c / udp_ocu.cpp / udp_arm.cpp / udp_sdk.cpp / sdk_api.cpp
inc/    base_struct.h / mem_node.h / udp_ocu.h / comm.h / can.h
Data/   运行数据
```

---

## 3. 共享内存通信协议

### 3.1 共享内存段

| 名称 | Key | 方向 | 内容 |
|------|-----|------|------|
| `MEM_SPI` | 0x0001（0001） | hardware → control（反馈）/ control → hardware（指令） | IMU、电机状态、控制目标 |
| `MEM_CONTROL` | 4999 | interface / control | 导航与上位指令（大小 2048） |

`MEM_SPI` 按 `inc/spi_node.h` 的 `_SPI_TX` / `_SPI_RX` 逐字段 `setDataFloat` 写入。电机字段统一为 `[MAX_MEM_CHANNELS][MAX_MOTOR_NUM]`（通道 × 电机槽位）。

### 3.2 下发字段（control → hardware，`_SPI_TX`）

| 字段 | 单位 | 说明 |
|------|------|------|
| `q_set` | deg | 位置目标（MIT 模式输入） |
| `dq_set` | deg/s | 速度目标（与反馈 `dq` 同单位），轮足靠它下发轮速 |
| `q_reset` | deg | 上电 / 回零目标 |
| `tau_ff` | N·m | 力矩前馈（已乘 `mem_connect`、`soft_weight`） |
| `kp` / `ki` / `kd` | — | 阻抗参数 |
| `max_i` | A | 电流限幅 |
| `stiff` | — | 刚度系数 |
| `en_motor` / `reset_err` | — | 使能、回零标志 |

> 带 `_servo` 后缀的字段是伺服从属通道（如手臂），映射同主通道。**新增字段必须同步三处**：control `src/motor_data_convert.cpp`、`src/memory_share.cpp`，以及 hardware 的同一份 `inc/spi_node.h`。

### 3.3 关键宏

`vmc_inc/base_struct.h`：

| 宏 | 值 | 说明 |
|----|----|------|
| `MAX_MEM_CHANNELS` | 6 | 共享内存通道数（0~3 普通电机，4~5 特殊执行器） |
| `MAX_MOTOR_NUM` | 8 | 每通道最大电机数 |
| `MAX_MEM_CHANNLE` | 8 | 每通道电机槽位数（与 `MAX_MOTOR_NUM` 一致） |

---

## 4. 运动控制（control）

### 4.1 机型宏与构建模式

机型由 `vmc_inc/base_struct.h` 的 `ROBOT_*` 宏选择，同一时刻只允许一个为 1（`#if (... ) > 1 #error` 编译期自检，同时避免链接期同名符号冲突）。`build.sh --sim --robot=<名称>` 会自动把对应宏置 1、其余置 0。

| `--robot=` | 机器人 | DOF | 策略宏 |
|------------|--------|-----|--------|
| `Mini` | Mini 全身双足 | 10 | `ROBOT_MINI_ONNX_MJLAB` |
| `TinkerV4` | Tinker V4 双足 | 10 | `ROBOT_TINKERV4_ONNX_MJLAB` |
| `TinkerV4W` | Tinker V4W 轮足 | 10（8 腿 + 2 轮） | `ROBOT_TINKERV4W_ONNX_MJLAB` |
| `TinkerV3` | Tinker V3 双足 | 12 | `ROBOT_TINKERV3_ONNX` / `_MJLAB` / `_ALLOBS_ONNX_MJLAB` |
| `RLBOYV2` / `RLBOYV3` | RL Boy | 10 | `ROBOT_RLBOYV2_ONNX_MJLAB` / `ROBOT_RLBOYV3_ONNX_MJLAB` |
| `LingLoong` | 灵龙基础版 | 14 | `ROBOT_LINGLOONG` / `_RUNNING` / `_ONNX_MJLAB` |

当前仓库默认为 `ROBOT_MINI_ONNX_MJLAB = 1`。

### 4.2 策略文件与输入规格

| 策略文件 | 机器人 | DOF | 单帧 obs | 历史帧 | 总输入 | 动作 |
|----------|--------|-----|----------|--------|--------|------|
| `rl_mini_onnx_mjlab.cpp` | Mini | 10 | 44（单帧） | LSTM 隐态 | 44 + 4×256 | 10 |
| `rl_tinkerv4_onnx_mjlab.cpp` | TinkerV4 | 10 | 44 | 21 | 924 | 10 |
| `rl_tinkerv4w_onnx_mjlab.cpp` | TinkerV4W | 10 | 39 | 21 | 819 | 10 |
| `rl_tinkerv3_onnx.cpp` / `_mjlab` | TinkerV3 | 12 | 46 | 10 | 460 | 12 |
| `rl_tinkerv3_allobs_onnx_mjlab.cpp` | TinkerV3 allobs | 12 | 62 | 10 | 620 | 12 |
| `rl_rlboyv2_onnx_mjlab.cpp` | RLBoyV2 | 10 | 41 | 10 | 410 | 10 |
| `rl_rlboyv3_onnx_mjlab.cpp` | RLBoyV3 | 10 | 40 | 10 | 400 | 10 |
| `rl_lingloong_onnx.cpp` | LingLoong | 14 | 56 | 21 | 1176 | 14 |
| `rl_linglong_onnx_mjlab.cpp` | LingLoong mjlab | 14 | 52 | 10 | 520 | 14 |

### 4.3 Mini 单帧观测（44 维）

Mini 的 44 维布局与 TinkerV4 一致，但**不做历史帧堆叠**（LSTM 自带记忆）：

| 字段 | 区间 `[a:b]` | 缩放 |
|------|--------------|------|
| 保留位（恒 0） | `[0:3]` | — |
| 速度指令 `(vx, vy, dyaw)` | `[3:6]` | ×1.0 |
| 机身角速度 `omega` | `[6:9]` | ×1.0 |
| 投影重力 `gvec` | `[9:12]` | — |
| 关节位置偏差 `(q - q_default)` | `[12:22]` | ×1.0（10 DOF） |
| 关节速度 `dq` | `[22:32]` | ×1.0 |
| 上一帧动作 `last_action` | `[32:42]` | — |
| 步态相位 sin + cos | `[42:44]` | — |

Mini 特有参数：

| 参数 | 值 | 说明 |
|------|-----|------|
| `action_scale_gains` | `{1,1,2,2,2,1,1,2,2,2}` | 各关节动作缩放 |
| `smooth_rc` | 0.03 | 动作低通系数 |
| `cycle_time` | 0.6 s | 固定，不随步态档位变化 |
| `action_scale` | `param_gait.yaml` 的 0.25 | |
| 推理周期 | `rl_gait.net_run_dt1` | 未配置时等于 `net_run_dt` |

### 4.4 LSTM 多路推理接口

`Onnx::onnxClass`（`loong_ctrl/src/rl/onnx.h`）同时支持单路与多路：

| 成员 | 用途 |
|------|------|
| `vecXf in, out` | 第 0 路（旧策略兼容使用） |
| `std::vector<vecXf> inVec, outVec` | 全部输入/输出路（下标 = 模型 graph 顺序） |
| `setInputShape(idx, {1,1,256})` | 覆盖某路输入形状（幂等，可每帧调用） |
| `reset()` | 释放 session，下次 `init()` 重新读盘（热重载基础） |
| `inputCount()` / `outputCount()` | 模型输入/输出路数 |

Mini 模型接口（5 输入 / 5 输出）：

```
输入：obs[1,44]（单帧）
      est_h_in / act_h_in / est_c_in / act_c_in  各 [1,1,256]
输出：actions[1,10]
      est_h_out / act_h_out / est_c_out / act_c_out  各 [1,1,256]
```

典型写法（`gait_src/rl_mini_onnx_mjlab.cpp`）：

```cpp
onnx.init("Model_LAB/Trot_2/policy.onnx", "mini");
onnxPtr->setInputShape(0, {1, obs_size});
onnxPtr->setInputShape(1, {1, 1, rnn_hidden_size});   // 其余 3 路同理
onnxPtr->inVec[0] = obs_now;
onnxPtr->inVec[1] = est_h_in;
onnxPtr->run();
action_onnx = onnxPtr->outVec[0];
est_h_in = onnxPtr->outVec[1];                        // 状态回灌
```

> - 第 0 路输出同步到旧 `out`，单路策略代码无需改动；
> - `run()` 尺寸不匹配抛 `runtime_error`（带路数/期望/实际 size），无人捕获会 terminate 进程；
> - 可选键：`gvec_bias_x/y/z` 给投影重力观测加 IMU 零偏补偿。

### 4.5 速度指令限幅

Mini 每帧入口对 `vmc_all.tar_spd` 做硬限幅：vx ∈ `[-MAX_SPD_X*0.5, MAX_SPD_X]`，vy ∈ `±MAX_SPD_Y`，yaw ∈ `±MAX_SPD_RAD`。`MAX_*` 来自 `param_gait.yaml` 的 `vmc_param` 段（改 yaml 无需重编）。Mini 当前取值：`max_spd_x = 0.6`、`max_spd_y = 0.35`、`max_spd_rotate = 55.0 °/s`。

> Mini 的偏航方向为 `cmd_rate_temp = -vmc_all.tar_spd.z / 57.3 * 1.5`（取负）；TinkerV4 不取负。yaw 反向时先查这一处。

### 4.6 步态相位与停止逻辑

mjlab 系列：仅 `cmd_mag > 0.1` 时相位递增 `phase += gait_freq * dt`；停止判定 `cmd_mag < 0.1`（含 dyaw），立即归零。相位信号进入观测的末尾（sin/cos）。

### 4.7 轮足速度通道（TinkerV4W）

轮子不走位置环，走共享内存速度通道：

| 下发量 | 取值 | 说明 |
|--------|------|------|
| `q_set[mid]` | `q_now[mid]` | 跟随实测，位置环不产生额外力矩 |
| `dq_set[mid]` | `wheel_v_cmd * WHEEL_DIR_SIGN[k] * 57.3` | rad/s → deg/s |
| `set_t[mid]` | 0 | 无扭矩前馈 |

底层等价 `tau = kd * (dq_set - dq)`。常量：`WHEEL_ACTION_SCALE = 16.0`、`WHEEL_V_MAX = 32.0 rad/s`、`WHEEL_DIR_SIGN = {1,1}`。

### 4.8 Mini 上身手势系统

实现在 `gait_src/rl_mini_onnx_mjlab.cpp` 的 `Gait_RL_Update_2` 末尾。

**按键语义**

| 按键 | 枚举 | 触发 | 内容 |
|------|------|------|------|
| A | `GEST_SHAKE_HEAD` | 按住 | 颈部左右摇 |
| B | `GEST_ARM_DANCE` | 按住 | 双手舞蹈（双谐波 + 错相 + 幅度包络） |
| X | `GEST_HANDSHAKE_L` | 按住 | 左手握手（前伸 + 上下握，1.0 Hz） |
| Y | `GEST_ARMS_UP` | 单击 | 30 s 编舞（20 拍，腰 + 头 + 双臂） |
| A + Y | 热重载 | 静止站立按住 ≥0.3 s | `onnx.reset()` + `init()` |

优先级 `B > A > X > Y`；按 B/A/X 立即打断 Y 编舞。

**关节通道映射**

| 部位 | 位置 | 行程 / 限位 |
|------|------|-------------|
| 腰部 `waist_yaw` | `can0` ch5（`MINI_CH_WAIST`） | 机械 ±0.8 rad，代码 clamp ±38° |
| 颈部 `head_yaw` | `can0` ch6（`MINI_CH_NECK`） | 机械 ±1.0 rad，代码 clamp ±50° |
| 左臂 | `can2` ch0-3 | `q_set_servo` 下标 0-3 |
| 右臂 | `can3` ch0-3 | `q_set_servo` 下标 10-13（镜像安装） |

手臂通道（左臂语义）：ch0 `shoulder_pitch` ±40°；ch1 `shoulder_roll` [-85°, +40°]；ch2 `shoulder_yaw` ±28°；ch3 `elbow_pitch` [-56°, +88°]（右臂 ch1 限位镜像）。

**三张符号表（严禁混用）**

| 表 | 用途 | 右臂取值 |
|----|------|----------|
| `kArmSign[2][4]` | 姿态镜像 | `{-1,-1,-1,+1}`（肘同向） |
| `kArmSwingSign[2][4]` | 步态摆臂相位 | `{-1,-1,-1,-1}`（左右反相） |
| `kGestOscSign[2][4]` | 手势振荡方向 | ch0 与左臂同号 |

方向异常只改对应符号格，不要动姿态基准 `kArmPoseDeg = {2,10,0,70}`（自然垂臂）；行走时叠加随腿实测角的摆臂（`kArmSwingDeg = 22°`，ch0 + ch3 联动）。

**按键检测状态机**

- 遥控原始按键约 4 Hz 脉冲 → `key_filter()` 非对称泄漏积分：按下 `+2`、松开 `-1`，累计满 6 置 1、降到 ≤1 置 0；
- 不能用 `ocu.key_*_reg` 做边沿检测（主循环已在之前同步）；
- `gesture_armed`：手势键全部松开（或正按 X）才解锁；
- `kGestureGraceT = 0.4 s`：手势短暂丢失后恢复保留相位，避免脉冲按键造成"走一下停一下"。

**Y 分段编舞（`kArmsUpSeq`）**

```cpp
struct GestSeg {
    float dur;                 // 段时长(s)
    float lift[4], lift_r[4];  // 左臂静态偏移 / 右臂额外偏移
    float osc[4], harm2[4];    // 基波 / 2 次谐波幅度(deg)
    float phase[4];            // 各通道相位(deg)
    float hz, arm_ph;          // 段内频率 / 左右臂相位差
    float osc_r_scale;         // 右臂振荡: 1 同相 / 0 静止 / -1 反相
    float waist_lift, waist_osc, waist_hz;
    float head_lift,  head_osc,  head_hz;
};
```

20 拍共 30 s（`kArmsUpSeqTotal = 30.0`，**改 `dur` 必须同步该宏**）：起势抬臂 → 单手高举 ×2 → 推掌 → 侧平举 → 画圈 → 跷跷板 → 单臂划圈 → 扭腰大摆 → 合掌 → 快速抖手 ×2 → 静止气口 → 大幅跷跷板 → 反向画圈 → 单手举落 → 外展开合 → 举手甩腕 → 放低摆 → 收势归中。

实现要点：

1. 段内包络 `env = 0.30 + 0.70 × sin²(π·t/dur)`，段间不断流；
2. 段间过渡 `kArmsUpFltHz = 2.0 Hz`（τ≈80 ms），避免 60° 姿态跳变猛甩；
3. 单击自动播放 `y_auto` latch，累计 `kArmsUpSeqTotal` 自动收手。

**调参入口**

| 目标 | 修改点 |
|------|--------|
| 某拍幅度 | 该段 `lift` / `lift_r` / `osc` |
| 左右不对称 | `lift_r`、`osc_r_scale` |
| 节奏 | 该段 `dur`（并同步 `kArmsUpSeqTotal`） |
| 画圈/交替 | `phase[]`（pitch/roll 差 90°）、`arm_ph`（180°） |
| 腰/头幅度 | `waist_osc` / `head_osc`（过大影响平衡） |
| 过渡柔和度 | `kArmsUpFltHz`、`kArmsUpEnvMin` |

**调试打印**：`ARM:: pose...`（参数汇总）、`[GESTURE] start/stop`、`[GESTURE] Y auto-play start/done`、`GEST:: id=N seg=M t=... L=[...] R=[...]`（每 0.25 s，`seg` 即当前拍号）。

**依赖 yaml 键**：`param_gait.yaml` 的 `rl_gait.def_act6`（脖子中位）、`imp_param.kp_q05/kd_q05`（腰）、`kp_q06/kd_q06`（颈）、`servo_imp_param.servo_kp_*/kd_*`（双臂）；`param_robot.yaml` 的 `servo_param.init_q00..03 / init_q10..13`（手臂机械零位，配 0）；`param_motors.yaml` 的 can0 ch5/ch6、can2/can3 电机类型。`robot_param.type` 必须为 `5`（TINKER_V4），否则上身输出分支不生效。

---

## 5. 硬件抽象层（hardware）

### 5.1 CAN 与电机

- 4 路 SocketCAN（can0~can3），1 Mbps，每通道 8 个电机槽位；
- 协议：MIT（达妙 DM / 灵足 LZ）、ECOS（EC 系列）、维泰私有协议；另有串行舵机 FT_SERVO、RS485 夹爪、LinkerHand O6（can4/can5）、AGICAP 超级电容（CAN ID 8）。

`param_motors.yaml` 的 `motor_types` 取值（节选）：

| 值 | 型号 | 协议 | 力矩限幅 | 速度限幅 |
|----|------|------|----------|----------|
| 10 | DM_3508 | MIT | ±5 N·m | ±50 rad/s |
| 11 | DM_J4310 | MIT | ±10 N·m | ±30 rad/s |
| 12 | DM_J4340 | MIT | ±28 N·m | ±8 rad/s |
| 13 | DM_6006 | MIT | ±12 N·m | ±45 rad/s |
| 15 | DM_8006 | MIT | ±120 N·m | ±45 rad/s |
| 20~24 | EC_10020 / 6408 / 8112 / 8116 | ECOS | 60~300 N·m | ±18 rad/s |
| 30~34 | LZ_RS00 / RS01 / RS02 / RS06 / EL05 | MIT | 6~36 N·m | 33~50 rad/s |
| 40 | WEITAI | 维泰私有 | 驱动器侧 | — |
| 50 | AGICAP | CAN | — | — |
| 51 | GRIPPER_RS485 | RS485 | — | — |
| 60 | LINK_HAND | SocketCAN | — | — |
| 70 | FT_SERVO | 串口 | — | — |

### 5.2 参数文件

`param_imu.yaml`：`imu_usb_enable`（0 关 / 1 微雪 / 2 超核 / 3 Forsense）、`imu_baudrate`、`audio_usb_enable`、`rc_usb_enable`（0 关 / 1 Simple RC / 2 USB 手柄）、`cpu_bind_num`、`robot_id`、`mems_param.att_bias/gyro_bias`。

`param_motors.yaml`：`system.fast_reset`、各通道 `motor_types`、`motor_qflag`（±1 编码器方向）、`motor_mTau`（最大力矩）、`motor_q_off`（零位偏移 °）、`motor_cal`（上电标定）、`motor_mode`（0 位置 MIT / 1 速度）、`gripper_rs485.*`。

### 5.3 MuJoCo 仿真线程

`-DSIM=ON` 时由三条线程/模块替换真实硬件：

| 模块 | 职责 |
|------|------|
| `sim_test/common/mujoco_sim_thread.cpp` | 物理步进、渲染 30 Hz、键盘鼠标交互、虚拟遥控 |
| `sim_feedback.cpp` | 关节状态 + IMU 写入 `motor_chassis` / `spi_rx` |
| `sim_control.cpp` | 读取控制指令，计算 `tau = kp*(set_q - q) - kd*qd + set_t` |

仿真频率 500 Hz（各机型 `param_sim.yaml` 的 `dt: 0.002`）。关节阻尼 0.15、摩擦 0.2、足部额外阻尼 2.0、地面摩擦 1.0。初始高度（`init_height`）：Mini 0.418 m（MiniFull 0.425 m，TinkerV4W 0.311 m，TinkerV4 0.42 m）。

Mini 模型：源为 RLBoy mini v1 的 `rlboy.xml`，已补齐执行器/地面/光照。10 DOF 均为腿部（髋偏航/横滚/俯仰、膝、踝 ×2），腰/双臂/头为固定链。电机：髋偏航/横滚/踝 DM_6006 11 N·m，髋俯仰/膝 DM_8006 20 N·m；足底为机身 box + 小腿 box + 每脚 4 条 capsule（r=0.007 m）。初始站姿 hip_roll ∓0.05 / hip_pitch −0.18 / knee 0.40 / ankle −0.22。`MiniFull` 使用同目录 `mini_full.xml`，放开腰、颈与双臂共 20 DOF。

### 5.4 轮足驱动约定（TinkerV4W）

| 约定 | 说明 |
|------|------|
| 轮子槽位 `kp` 必须为 0 | 公共控制律 `tau = kp*(set_q - q) - kd*qd + set_t`，非零 kp 会把轮子拉死 |
| 靠 `set_t` 前馈驱动 | 轮速由 XML 关节阻尼（damping=0.05）自然限制 |
| 反馈 `q_now` 单调累积 | 连续关节无回绕，`qd_now` 正常 |
| `motor_mode: 1` | 标记速度模式槽位，仿真线程仅作约定记录 |

---

## 6. 上位接口（interface）

`omni-rob-lab-interface` 编译产物为 `navigation_task_tinker_usbcan`，负责遥控、上位机 SDK 与导航数据的 UDP 收发桥接。`src/main.cpp` 中定义的端口与共享内存：

| 定义 | 值 | 用途 |
|------|-----|------|
| `SERV_PORT` | 8889 | 遥控 / OCU 数据通道 |
| `SERV_PORT_ARM` | 9000 | 机械臂 / 上层控制通道（`udp_arm.cpp`） |
| `SERV_PORT_SDK` | 8888 | 上位机 SDK 通道（`udp_sdk.cpp` / `sdk_api.cpp`） |
| `SERV_PORT_MAP` | 6666 | 地图 / 导航通道（`EN_MAP = 0` 时关闭） |
| `MEM_CONTROL` | 4999 | 与 control 交互的共享内存（`MEM_SIZE = 2048`） |

对外提供 `UDP_OCU_TX()`、`UDP_OCU_TX_SDK()` 等收发接口（`inc/udp_ocu.h`），数据帧为紧凑二进制浮点序列（`floatFromData` 逐字段解析/打包）。`_NAV_RX` / `_NAV_TX` 为导航数据结构。

---

## 7. 配置文件索引

| 文件 | 位置 | 关键内容 |
|------|------|----------|
| `param_gait.yaml` | `sim_test/<机器人>/Param/` 或设备 `Param/` | `vmc_param`（速度上限）、`imp_param`（阻抗增益）、`servo_imp_param`（伺服增益）、`rl_gait`（`net_run_dt` / `net_run_dt1` / `def_act6` / `gvec_bias_*`） |
| `param_robot.yaml` | 同上 | `robot_param.type`（Mini=5）、`servo_param.init_q*` 机械零位 |
| `param_motors.yaml` | 同上 | 电机类型、方向、零位、限幅、控制模式 |
| `param_imu.yaml` | 同上 | IMU 类型/波特率、遥控类型、绑核 |
| `param_sim.yaml` | `sim_test/<机器人>/` | XML 路径、步长 `dt`、viewer、初始高度 |

> 参数修改的一般规律：`param_gait.yaml` / `param_motors.yaml` 中的数值类参数多数**无需重新编译**（启动时加载）；写在 `rl_*.cpp` 常量里的参数（限幅、符号表、编舞）需要重编。

---

## 8. 构建系统

### 8.1 CMake 与 SIM 开关

- `option(SIM "Enable simulation mode" OFF)`，仿真时定义 `SIM` 宏并以 `#ifdef SIM` 条件编译；
- 产物输出：Linux 交叉编译 → `build/`；Windows 交叉编译 → `build-clang/`；仿真 → `build_sim*/`。

### 8.2 toolchain 与脚本

| 文件 | 说明 |
|------|------|
| `toolchain-clang.cmake` | Windows MSYS2 Clang + lld + sysroot |
| `toolchain.cmake` / `toolchain-arm64-linux.cmake` | Linux aarch64 GCC 交叉工具链 |
| `build.sh` | 统一入口：`--sim[=ROBOT]` / `--robot=` / `--clean` / `--keep-macro` / `--auto-macro` |
| `run_sim.sh` | 仿真编译 + 资源同步 + 运行（Onnx 符号链接便于热重载） |
| `setup_x64_libs.sh` | x86_64 依赖准备（ONNX Runtime、libstdc++、quill，带符号校验） |
| `run_cmake_clang.ps1` | Windows 一键 Configure + Ninja Build |
| `run_cmake.sh` / `run_cmake_make_only.sh` | Linux GCC 全量 / 增量编译 |
| `update_program.sh` / `deploy.sh` / `deploy.ps1` | SCP 部署 |

### 8.3 仿真资源同步

见 [USAGE.md 2.3 节](USAGE.md#23-仿真资源配置)：Param 目录、Onnx（`Model_LAB/Trot_2/`）、urdf 三份资源按机型同步到构建目录。

---

## 9. 开发约定与已知问题

### 9.1 强约束

| 约束 | 原因 |
|------|------|
| control 与 hardware 的 `spi_node.h` 必须同版本 | 共享内存结构体布局一致，新增字段（如 `dq_set`）错位会导致数据错误 |
| `ROBOT_*` 宏同时只能一个为 1 | 编译期 `#error` 自检 + 避免链接期同名全局符号冲突 |
| 机型宏变更必须重新 configure | `run_sim.sh` 只增量编译，不会重新 configure |
| 替换模型保持文件名不变 | Onnx 目录为符号链接，改名等于换路径 |
| 热重载仅限静止站立 | 行走中 reset 会清空 LSTM 隐态导致失稳 |
| 手臂动作峰值必须落在 `kArmLimitDeg` 内 | 超限时实机电机硬顶、仿真关节卡住，表现为动作"顶死" |

### 9.2 历史坑位（已修复，排查时参考）

| 现象 | 根因 | 修复 |
|------|------|------|
| `undefined reference to quill::...` | `libquill.a` 为 1538 字节空壳 | `setup_x64_libs.sh` 增加符号校验 |
| `undefined reference to Gait_RL_Update_1` | `gait_src/*.cpp` 未重新 glob | 改用 `file(GLOB ... CONFIGURE_DEPENDS)` |
| 按 X 启动 RL 后进程退出 | LSTM 模型按单路喂数，`run()` 抛 `runtime_error` | `onnxClass` 支持多路 + 维度核对 |
| Mini 按 B/X 退出 RL | `gait_switch` 按键沿切换 stand/trot，Mini 无 stand 模型 | `locomotion_sfm.cpp` `case 18` 屏蔽 |
| 改了宏行为不变 | `run_sim.sh` 不做 configure | 切机型先跑 `build.sh --sim --robot=X` |

### 9.3 策略接入检查清单（新机型/新模型）

1. `vmc_inc/base_struct.h` 打开对应 `ROBOT_*` 宏（其余置 0）；
2. `sim_test/<机器人>/Onnx/policy.onnx` 的输入路数与每路维度与代码一致；
3. `robot_param.cpp` 参数字典键顺序与模型 DOF 一致；
4. 观测字段顺序、缩放系数、历史帧排列方式（帧主序/项主序）与训练侧对齐；
5. 速度指令限幅与训练命令范围一致；
6. 动作缩放 `action_scale` 与 `action_scale_gains` 与训练侧一致；
7. 先在仿真验证站立 → 行走 → 抗扰，再上实机。

---

## 10. 机械与电气资料

| 资料 | 技术要点 |
|------|----------|
| `v1.3_三维模型/` | 覆盖头（上/下盖、连接件）、耳、胸腔（前后侧、Y 字外观件、打印骨架、支撑板、电池盖板）、腰（结构件 1/2）、胯（前/后侧）、腿（大腿/小腿外观件与藏线结构件、足、二三关节连接件、侧摆电机固定件、踝关节碳板）、臂（yaw/roll/pitch 外观件、手部、胳膊连接）、雷达固定件、IMU 垫板、控制板/电源支板 |
| `v1.3_BOM表/bom表.xlsx` | 结构件、电机、标准件清单与数量 |
| `v1.3_硬件接线图/青龙Miniv1.2整机电气原理连接图.pdf` | 主控（ODROID-C4）、4 路 CAN 拓扑、IMU/遥控/雷达接口、供电与超级电容接线 |

装配与走线设计特征：腿部与胸腔均提供"外观件 + 藏线结构件"双层结构，线束沿结构件内部通道布置；踝关节采用碳板加强；大腿侧摆电机有独立固定件。

---

## 附：术语表

| 术语 | 含义 |
|------|------|
| VMC | Virtual Model Control，虚拟模型控制，把任务空间虚拟力映射为关节力矩 |
| MIT 模式 | 电机位置 + 速度 + 力矩前馈 + Kp/Kd 阻抗控制模式 |
| ECOS | 因时/EC 系列电机 CAN 协议 |
| obs | 策略网络单帧观测向量 |
| term-major | 观测按字段分块、每块连续存放 N 帧的排列方式 |
| 热重载 | 运行中 `onnx.reset()` + `init()` 重新加载模型文件 |
| LSTM 隐态 | 递归网络的 hidden/cell 状态（Mini 为 est/act 两组 h/c） |