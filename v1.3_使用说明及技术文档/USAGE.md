# MiniLoong 使用指南

本文档面向首次接触青龙 Mini 的开发者与复现者，覆盖**环境准备 → 仿真上手 → 机型与策略切换 → 交叉编译 → 实机部署 → 问题排查**全流程。技术原理与接口细节见 [TECHNICAL.md](TECHNICAL.md)。

---

## 目录

1. [环境准备](#1-环境准备)
2. [仿真运行](#2-仿真运行)
3. [仿真交互操作](#3-仿真交互操作)
4. [Mini 手势体验](#4-mini-手势体验)
5. [策略替换与热重载](#5-策略替换与热重载)
6. [ARM64 交叉编译](#6-arm64-交叉编译)
7. [实机部署](#7-实机部署)
8. [参数调整速查](#8-参数调整速查)
9. [常见问题排查](#9-常见问题排查)
10. [机械与电气资料使用](#10-机械与电气资料使用)

---

## 1. 环境准备

### 1.1 x86_64 仿真环境

| 组件 | 要求 |
|------|------|
| 操作系统 | Ubuntu 20.04 / 22.04（x86_64） |
| 编译工具 | CMake ≥ 3.10、GCC ≥ 9 或 Clang |
| 物理引擎 | MuJoCo ≥ 3.2，`pip3 install mujoco` |
| 推理库 | ONNX Runtime 1.21.x（x86_64 版随 `loong_ctrl/third_party/` 提供） |
| 运行库 | libstdc++ 需导出 `GLIBCXX_3.4.29+` |

首次编译前建议执行依赖准备脚本（会校验 ONNX Runtime / libstdc++ / quill 静态库，quill 空壳会直接报错）：

```bash
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
bash setup_x64_libs.sh
```

> MuJoCo 也可手动安装：`pip3 install mujoco`，hardware 的仿真模式会自动检测库路径并创建软链接。

### 1.2 ARM64 交叉编译环境（二选一）

**方式 A：Windows + MSYS2 Clang（推荐）**

| 组件 | 路径 |
|------|------|
| MSYS2 | `C:\msys64` |
| Clang 22.x | `C:\msys64\mingw64\bin\clang.exe` |
| CMake 4.x / Ninja / lld | 同目录 |

sysroot 位于各仓库 `build/sysroot/`（Ubuntu 20.04 arm64 系统库，含 glibc 2.31、libstdc++ GCC9、libpthread、libboost-system 1.71）。若需重建，可用 `setup_sysroot.ps1`（control / interface 提供）。

**方式 B：Linux + GCC**

```bash
sudo apt install gcc-9-aarch64-linux-gnu g++-9-aarch64-linux-gnu cmake make
```

### 1.3 Docker（可选）

三个子仓库均提供 `Dockerfile` 与 `build_docker.sh`，适合快速获得一致的编译环境：

```bash
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
bash build_docker.sh
```

---

## 2. 仿真运行

仿真由两个进程组成，通过共享内存 `MEM_SPI`（Key 0001）自动握手，**启动顺序不限**：

| 进程 | 作用 |
|------|------|
| `omni-rob-lab-hardware` | MuJoCo 物理仿真线程：积分动力学、渲染、写 IMU/关节反馈 |
| `omni-rob-lab-control` | 步态与 RL 策略：读反馈、算力矩/位置目标、写下发指令 |

### 2.1 hardware 侧

```bash
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware

bash build.sh --sim=Mini          # 编译 Mini 仿真（产物 → build_sim/）
bash build.sh --sim=Mini --clean  # 清除重建

bash run_sim.sh --robot=Mini      # 编译 + 启动仿真
bash run_sim.sh --robot=Mini --no-viewer   # 无头模式（服务器/CI）
bash run_sim.sh --robot=Mini --no-build    # 跳过编译
```

切换机器人时脚本会自动检测并全量重编，同机器人增量编译。可选机型：`RLBOYV3`（默认）、`RLBOYV2`、`Lingloong`、`TinkerV32`、`TinkerV4`、`TinkerV4W`、`Mini`、`MiniFull`。

### 2.2 control 侧

```bash
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control

# 切机型必须走 build.sh：它会同步 vmc_inc/base_struct.h 的 ROBOT_* 宏
bash build.sh --sim --robot=Mini

# 运行（默认增量编译）
bash run_sim.sh Mini
bash run_sim.sh --robot=Mini
bash run_sim.sh --robot Mini
bash run_sim.sh Mini --no-build    # 直接运行已有产物
bash run_sim.sh Mini --clean       # 删除构建目录全量重建后运行
bash run_sim.sh --help
```

`run_sim.sh` 参数说明：

| 参数 | 说明 |
|------|------|
| `<机器人>` / `--robot=X` / `--robot X` | 指定机型（对应 `sim_test/` 目录名），默认 `RLBOYV3` |
| `--no-build` | 跳过编译直接运行（要求已 configure 且二进制存在） |
| `--build` | 强制增量编译（默认） |
| `--clean` | 删除 `build_sim_<机器人>/` 后全量重建再运行 |
| `-h` / `--help` | 打印用法 |

> **关键规则**：`run_sim.sh` **不同步机型宏**，只做一致性检查。切换机型前必须先执行 `bash build.sh --sim --robot=X`，否则增量编译会用当前宏编成其它机型。只想编译、不改宏用 `bash build.sh --sim --keep-macro`。

### 2.3 仿真资源配置

`run_sim.sh` 会自动把资源同步到 `build_sim_<机器人>/`：

| 源 | 目标 | 说明 |
|----|------|------|
| `sim_test/<机器人>/Param/*` | `build_sim_<机器人>/Param/` | gait / imu / motors / robot 参数 |
| `sim_test/<机器人>/Onnx/*.onnx` | `build_sim_<机器人>/Model_LAB/Trot_2/` | 策略模型（整目录符号链接，失败自动回退拷贝） |
| `sim_test/<机器人>/urdf/*` | `build_sim_<机器人>/urdf/` | 机器人 URDF |

---

## 3. 仿真交互操作

### 3.1 可视化快捷键

| 按键 | 功能 | 按键 | 功能 |
|------|------|------|------|
| `F1` | 坐标系 | `F2` | 接触力 |
| `F3` | 质心 | `F4` | 执行器 |
| `F5` | 肌腱 | `F6` | 关节标签 |
| `F7` | 渲染模式（实体/透明） | `F8` | 惯量椭球 |
| `F9` | 切换重力 | `F10` | 机器人网格 |
| `F11` | 快捷键帮助 | `P` | 悬挂模式（释放/锁定） |
| `Space` | 暂停/继续 | `J` | 虚拟遥控器开关 |
| `Esc` | 关闭窗口 | | |

### 3.2 鼠标操作

| 操作 | 功能 |
|------|------|
| 左键拖拽 | 旋转视角 |
| 右键 / 滚轮 | 缩放 |
| 中键拖拽 | 平移 |
| 双击机器人 | 选中 base_link |
| 双击后拖拽 | 施加外力/力矩（测试抗扰） |

### 3.3 虚拟遥控器（`J` 键启用）

ABXY 按键 → 键盘：

| 键盘 | 手柄键 | 键盘 | 手柄键 |
|:---:|--------|:---:|--------|
| `1` | A | `2` | B |
| `3` | X | `4` | Y |
| `5` | Start | `6` | Back |
| `7` | 左摇杆按下 | `8` | 方向上 |
| `Q` / `E` | LB / RB（`RC_TURN_IS_QE=0` 时） | | |

摇杆 → 键盘（Mini 为 `RC_TURN_IS_QE = 0`）：

| 键盘 | 通道 | 功能 |
|:---:|:---:|------|
| `W` / `S` | ch1 | 前进 / 后退 |
| `A` / `D` | ch0 | 左移 / 右移 |
| `←` / `→` | ch2 | 转向 |
| `↑` / `↓` | ch3 | 油门 / 速度档 |

> 键盘 → `raw_controller_data` → `ocu.key_*` 的链路与真实 USB 手柄完全一致，仿真调通的操作可直接迁移到实机。

---

## 4. Mini 手势体验

进入 RL 步态后，按遥控键触发上身动作（实机与仿真一致）：

| 按键 | 触发方式 | 动作 |
|------|----------|------|
| A | 按住 | 颈部左右摇 |
| B | 按住 | 双手舞蹈（双谐波复合波形） |
| X | 按住 | 左手握手（前伸 + 上下握，1.0 Hz） |
| Y | **单击** | 30 秒分段编舞（20 拍，腰 + 头 + 双臂） |
| A + Y | 静止站立时同时按住 ≥ 0.3 s | 策略热重载 |
| — | 优先级 | B > A > X > Y，按 B/A/X 会打断 Y 编舞 |

注意事项：

- 手势需先**解锁**：进入 RL 瞬间若正按着手势键，会被锁定直到全部松开（或直接按住 X）；
- 遥控按键为 ~4 Hz 脉冲，程序内部做了非对称去抖（按下 +2 / 松开 −1，累计 6 置 1），短按一闪可能不触发；
- Y 单击即自动播放整轮，无需按住；串口会打印 `[GESTURE] Y auto-play start` / `done`。

---

## 5. 策略替换与热重载

1. 将新模型命名为 `policy.onnx`（**必须保持文件名不变**，符号链接按名索引）；
2. 覆盖 `sim_test/Mini/Onnx/policy.onnx`；
3. 仿真实机通用：保持静止站立，同时按住 `A + Y` ≥ 0.3 s → 打印重载日志并重新读盘；
4. 行走中不可热重载（会清空 LSTM 隐态导致失稳）。

替换模型前务必核对**输入路数与维度**：Mini 模型为 5 输入 / 5 输出（1 路 obs + 4 路 LSTM 状态）。维度不匹配时 `run()` 抛 `runtime_error`，控制进程会终止。

---

## 6. ARM64 交叉编译

### 6.1 Windows（Clang + lld）

```powershell
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1          # 增量
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1 -Clean   # 清除重建
```

产物输出到 `build-clang/`。hardware / interface 仓库同名脚本用法一致。

### 6.2 Linux（GCC 9 aarch64）

```bash
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
bash run_cmake.sh              # 全量（清除 build 后重建）
bash run_cmake_make_only.sh    # 增量
```

产物输出到 `build/`。hardware 侧统一入口为：

```bash
bash build.sh              # ARM64 交叉编译（产物 → build_arm/）
bash build.sh --clean      # 清除重建
```

### 6.3 编译产物

| 仓库 | 产物 | 说明 |
|------|------|------|
| control | `control_task_arm_usbcan` | 主程序（ELF64 AArch64，PIE） |
| control | `liblite_arm64.so` | 核心控制逻辑共享库 |
| control | `libutil.a`、`lib/libqpOASES.a`、`lib/libyaml-cpp.a` | 静态库 |
| hardware | `hardware_task_tinker_usbcan_o` | 主程序 |
| hardware | `motors/Gripper/Gripper_sdk/libgripper_sdk.so` | 灵巧手 SDK |
| hardware | `output/libserial.a`、`lib/libyaml-cpp.a` | 静态库 |
| interface | `navigation_task_tinker_usbcan` | 通信接口程序 |

---

## 7. 实机部署

### 7.1 硬件准备

| 项目 | 说明 |
|------|------|
| 主控 | ARM64 Linux 单板（Radxa / ODROID-C4 / CoolPi 等），系统 Ubuntu 20.04 arm64 |
| CAN | 4 路 SocketCAN（can0 ~ can3），1 Mbps，每通道最多 8 个电机槽位 |
| 电机 | 达妙 DM / 灵足 LZ（MIT）、EC 系列（ECOS）、维泰（私有协议），按 `param_motors.yaml` 配置 |
| IMU | 微雪 / 超核 USB，或 Forsense RS232 |
| 遥控 | USB 手柄或 2.4G Simple RC |
| 其它 | 超级电容 AGICAP（CAN ID 8）、LinkerHand O6 灵巧手（can4/can5）、RS485 夹爪 |

### 7.2 部署文件

将以下文件放到目标设备**同一目录**：

```
control 侧：
  control_task_arm_usbcan
  liblite_arm64.so
  lib_files/libonnxruntime.so.1.21.0
  Param/（param_gait.yaml / param_robot.yaml / param_motors.yaml / param_imu.yaml）

hardware 侧：
  hardware_task_tinker_usbcan_o
  libgripper_sdk.so.0（由 libgripper_sdk.so 重命名）
  Param/（param_imu.yaml / param_motors.yaml）
```

- control 的 RPATH 为 `$ORIGIN;$ORIGIN/lib_files`，会从自身目录与 `lib_files/` 加载共享库；
- hardware 的 RPATH 为 `$ORIGIN`，启动时从可执行文件同目录读取 `Param/`；
- control 与 hardware 必须使用**同一版本** `inc/spi_node.h`（共享内存结构体布局一致）。

### 7.3 一键部署脚本

```bash
# control：修改 update_program.sh 内的目标 IP 与目录后执行
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
vim update_program.sh
bash update_program.sh
```

```powershell
# hardware：deploy.ps1 调用 deploy.sh，默认目标 odroid@192.168.8.202:/home/odroid/zdd_test_zhengxi
powershell -ExecutionPolicy Bypass -File deploy.ps1
# 或
bash deploy.sh
```

### 7.4 上电前参数检查清单（Mini）

| 文件 | 检查项 |
|------|--------|
| `param_motors.yaml` | can0 ~ can3 的 `motor_types` / `motor_qflag` 按实机填写（**不能留 0**）；Mini 腰 = can0 ch5、颈 = can0 ch6；右臂 = can3 ch0-3 |
| `param_robot.yaml` | `robot_param.type` 必须为 `5`（TINKER_V4）；`servo_param.init_q00..03 / init_q10..13` 配 0 |
| `param_gait.yaml` | `imp_param.kp_q05 / kd_q05`（腰，10.0 / 0.8）、`kp_q06 / kd_q06`（颈，5.0 / 0.5）；`servo_imp_param.servo_kp_* / servo_kd_*`（双臂）；`rl_gait.def_act6`（脖子中位） |
| `param_imu.yaml` | `imu_usb_enable`、`imu_baudrate`、`rc_usb_enable`、`cpu_bind_num` |

> 关节方向不对时改 `motor_qflag`；零位偏差改 `motor_q_off`；切勿在未固定/未吊装状态下直接上电行走。

---

## 8. 参数调整速查

| 想改的效果 | 改哪里 | 是否需重编 |
|------------|--------|-----------|
| 最大前后/侧向速度、偏航速度 | `param_gait.yaml` 的 `vmc_param.max_spd_*` | 否 |
| 关节阻抗（Kp/Kd）、力矩限幅 | `param_motors.yaml` 的 `motor_mTau` 等 / `param_gait.yaml` 的 `imp_param` | 否 |
| 手臂/腰/颈动作幅度 | `gait_src/rl_mini_onnx_mjlab.cpp` 的 `kArmPoseDeg` / `kArmsUpSeq` | 是 |
| 编舞某拍时长 | 该段 `dur`，**同时改** `kArmsUpSeqTotal` | 是 |
| 动作方向 | 三张符号表对应的一格（见技术文档） | 是 |
| 步态频率 | `cycle_time`（Mini 固定 0.6） | 是 |
| 仿真初始高度 | `sim_test/Mini/param_sim.yaml` 的 `init_height`（0.425 m） | 否 |

---

## 9. 常见问题排查

### 9.1 构建与运行

| 现象 | 原因 | 解决 |
|------|------|------|
| `undefined reference to quill::detail::...` | `libquill.a` 是空壳（1538 字节，仅 `__quill_stub`） | 换真实 x86_64 库（约 1.3 MB）；`setup_x64_libs.sh` 已内置符号检测 |
| `undefined reference to Gait_RL_Update_1` | 旧 build 缓存早于新增策略文件 | 重新 configure 或 `--clean` 全量重建（已用 `CONFIGURE_DEPENDS`） |
| `Ort::Exception ... File doesn't exist` | `onnx.init()` 路径与同步目标不一致 | 统一使用 `Model_LAB/Trot_2/`；`run_sim.sh` 已同步整个 `Onnx/*.onnx` |
| 改了 `ROBOT_*` 宏但行为不变 | `run_sim.sh` 只增量编译，不重新 configure | 先跑 `bash build.sh --sim --robot=<名称>` |
| 手设宏被覆盖 | 旧版 `build.sh` 无条件同步宏 | 现仅 `--robot=` / `--auto-macro` 时同步；只编译用 `--keep-macro` |
| `错误: 程序未找到` | 该机型从未编译过 | `bash build.sh --sim --robot=<名称>`；`build.sh` 只认 `--robot=X` 单等号格式 |

### 9.2 Mini 专项

| 现象 | 原因 | 解决 |
|------|------|------|
| 按 X 进 RL 后控制进程退出 | 模型为 LSTM 多输入，策略仍按单路喂数（obs 924 vs 44） | 核对模型路数与每路尺寸，参考技术文档「多路推理」 |
| 按 B/X 后退出 RL 或摔倒 | 按键沿触发 stand/trot 切换，而 Mini 无 stand 模型 | 已在 `vmc_src/locomotion_sfm.cpp` `case 18` 屏蔽（保持当前代码即可） |
| 按 A/B/X/Y 完全没反应 | 手势未解锁（进 RL 瞬间正按着键） | 全部松开一次，或按住 X |
| 按 Y 手只动一下就停 | Y 为单击自动播放整轮 | 属正常设计，串口可见 `Y auto-play start` / `done` |
| 腰/头动作时不动 | can0 ch5/ch6 的 `motor_types` 未填，或 `kp_q05/kp_q06` 为 0 | 补齐电机类型与阻抗增益 |
| 腰部扭动导致腿部不稳 | 编舞段 `waist_osc` 峰值 ±28°，与步态耦合 | 把第 9/17 段 `waist_osc` 降到 12~16，或降 `kp_q05` |
| 手臂顶死/动作卡住 | 通道最终值超出 `kArmLimitDeg` 限位 | 改参数前手算峰值（基准 + lift + osc + harm2） |

### 9.3 联调与部署

| 现象 | 排查 |
|------|------|
| control 与 hardware 数据错乱 | 核对两边 `inc/spi_node.h` 版本一致（尤其 `dq_set` 字段） |
| 实机电机不使能 | 检查 `en_motor`、CAN 波特率、供电与急停状态 |
| IMU 无数据 | `imu_usb_enable` 类型是否匹配、波特率、设备节点权限 |
| 遥控无响应 | `rc_usb_enable` 设置（1=2.4G Simple RC，2=USB 手柄）、接收机绑定 |

---

## 10. 机械与电气资料使用

| 资料 | 使用建议 |
|------|----------|
| `v1.3_三维模型/*.step` | 用 SolidWorks / Fusion 360 / FreeCAD 打开，可检查装配关系、干涉与走线空间；`*.pdf` 为对应 2D 图 |
| `v1.3_BOM表/bom表.xlsx` | 采购与装配清单，按表核对结构件与标准件数量 |
| `v1.3_硬件接线图/青龙Miniv1.2整机电气原理连接图.pdf` | 接线依据：供电分配、CAN 总线拓扑、IMU/遥控/雷达接口 |
| `Odroid-C4 v29.step`、`青龙nano2.0_雷神N10.step` | 主控与雷达占位模型，可并入整机装配做空间校验 |

复现建议顺序：

1. 按 BOM 采购结构件、电机、主控、IMU、电池与线材；
2. 依据电气原理图完成线束与 CAN 拓扑；
3. 先单电机联调（方向 `motor_qflag`、零位 `motor_q_off`、限幅 `motor_mTau`）；
4. 再整机吊装调试站立，最后落地行走；
5. 仿真验证过的策略与参数可直接迁移实机（观测/动作定义完全一致）。