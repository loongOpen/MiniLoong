# MiniLoong · 青龙 Mini 

> 全栈开源的小型人形机器人：22 自由度、80cm 身高，跑得通端到端 RL 步态 + VLA 操作，整机以 3D 打印件与碳纤维板为主，适合教育与二次开发。

[![Version](https://img.shields.io/badge/version-v1.3.0-red)](https://gitcode.com/openloong/MiniLoong/releases)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![DOF](https://img.shields.io/badge/DOF-22-orange)]()
[![Height](https://img.shields.io/badge/height-80cm-lightgrey)]()

<img width="271.5" height="362" alt="mini粉白打招呼 - 副本" src="https://github.com/user-attachments/assets/1d984843-03c1-4811-8f57-eff28227e9eb" />


[MiniLoong 演示视频（哔哩哔哩）](https://www.bilibili.com/video/BV1PqVZ63EBY/)

---

## 目录

- [项目简介](#项目简介)
- [v1.3 资料与发布下载](#v13-资料与发布下载)
- [v1.3 使用指南](#v13-使用指南)
- [原版资料与使用指南](#原版资料与使用指南)
- [许可证](#许可证)

## 项目简介

MiniLoong，中文名「青龙 Mini」是一个小型开源机器人项目，也是一台全栈开源的小型人形机器人。它以跑通端到端强化学习算法为核心，拥有 22 个自由度，包含腰部、双臂与头部。

在小尺寸机器人中，它同时具备跑端到端 RL 与模仿学习算法的能力；因为带双臂，还能直接跑 ACT、Diffusion Policy 等开源 VLA 操作模型，实现「小脑 + 大脑」融合开发。头部 1 自由度配合 OLED 屏可以表达情绪，接上 AI 模型即可做对话与交互动作。

**核心特性**

1. **超小体积、高自由度**：22 自由度，腰与头可转动，身高仅 80cm。
2. **端到端网络驱动**：下肢跑 RL 深度强化学习，上肢跑 VLA 模型完成操作任务。
3. **全链路开源**：机械设计、BOM、上下位机软件、ONNX 部署框架全部开源，部署框架与 Isaac、sim2sim 脚本完全同步。
4. **配套遥操作设备**：提供基于舵机的同构双臂遥操作软件，可满足上肢与腰部的数据采集需求。

**整机参数**

| 自由度 | 控制系统 | 强化学习 | 具身操作 | 面部交互 | 遥操作 |
| --- | --- | --- | --- | --- | --- |
| 头部 1 + 腰部 1 + 单臂 4 + 夹爪 1 + 每腿 5（合计 22） | 兼容树莓派、Odroid、Coolpi、RDK 地瓜等 | 开源 RL 算法支持站立与稳定行走，URDF 精度高，可 Zero-Shot 迁移 | 可跑 ACT、DP 等开源小型操作模型 | 面部采用 ESP32，可跑小智 AI 实现表情与语音 Agent 对话 | 提供同构双臂控制设备，支持双臂数据采集 |


---

## v1.3 资料与发布下载

> **2026-11-30 发布** · [📦 Release 详情](https://gitcode.com/openloong/MiniLoong/releases/tag/v1.3.0) · [⬇️ 下载完整资料包](https://gitcode.com/openloong/MiniLoong/releases/download/v1.3.0/MiniLoong_v1.3.0.zip)（377.6 MB） · [全部版本](https://gitcode.com/openloong/MiniLoong/releases)

v1.3 资料位于仓库根目录下的 `v1.3_*` 文件夹。v1.3 资料包含结构件工程图、电气资料和 Omni-Rob-Lab 三层软件。

| 资料 | v1.3 目录 | 原版对应位置 |
| --- | --- | --- |
| 物料清单 | [v1.3_BOM表](v1.3_BOM表/) | [v1.0_BOM表](v1.0_BOM表/) |
| 三维模型与工程图 | [v1.3_三维模型](v1.3_三维模型/) | [v1.0_三维模型](v1.0_三维模型/) |
| 下位机代码 | [v1.3_下位机代码](v1.3_下位机代码/) | [v1.0_下位机代码](v1.0_下位机代码/) |
| 电气接线图 | [v1.3_硬件接线图](v1.3_硬件接线图/) | [v1.0_硬件接线图](v1.0_硬件接线图/) |
| 电路板资料 | [v1.3_硬件电路板开源资料](v1.3_硬件电路板开源资料/) | [v1.0_硬件电路板开源资料](v1.0_硬件电路板开源资料/) |
| 稳定版程序与参数 | [v1.3_稳定版本](v1.3_稳定版本/) | [v1.0_稳定版本](v1.0_稳定版本/) |
| 使用说明与技术文档 | [v1.3_使用说明及技术文档](v1.3_使用说明及技术文档/) | [原版技术文档](#原版技术文档) |

**资产校验**

```
MiniLoong_v1.3.0.zip
sha256: f39c11812f0b725e1904d43f93e5dd425b37a5cb30903b403f3238a7034eb410
size:   377.6 MB
```

**历史版本**

| 版本 | 时间 | 说明 |
| --- | --- | --- |
| v1.3.0 | 2026-11-30 | 完整软硬件资料整合发布 |
| v1.2.0 | 2026-11-17 | 与 v1.3.0 指向同一提交，以资产差异为主 |
| v1.0.0 | 2025-12-17 | 首个公开版本：URDF 对齐实机、训练架构重构、新增头部方案、嵌入式升级 OmniRobLab V1.0 |


---

## v1.3 使用指南

- 机型：Mini（10 DOF 腿部，全身双足）
- 策略：强化学习 ONNX 策略，**LSTM 递归**结构（单帧观测 44 维 + 4 路 256 维隐状态）
- 特性：遥控 A/B/X/Y 上身手势、30 秒分段编舞、策略热重载、MuJoCo 越障仿真
- 平台：x86_64 Linux（仿真）/ ARM64 Linux（实机，如 Radxa、ODROID、CoolPi）

### v1.3 资料包中的软件更新

原资料包将这组软件更新记录为 v1.2（2026-11）。

**新增功能**

| 功能 | 说明 |
|------|------|
| Mini 全身双足机型 | 10 DOF 腿部 RL 步态，LSTM 递归策略；单帧观测 `obs[1,44]` + `est_h/act_h/est_c/act_c`（各 `[1,1,256]`），推理周期可用 `rl_gait.net_run_dt1` 单独配置 |
| 上身按键手势 | 遥控 A = 摇头、B = 双手舞蹈、X = 左手握手、Y = 30 秒分段编舞（20 拍，腰 + 头 + 双臂联动），支持按住手势连续播放 |
| 策略热重载 | 静止站立时同时按住 `A + Y` ≥ 0.3 s，控制进程重新从磁盘加载 `.onnx`，调参无需重启 |
| MiniFull 仿真机型 | 20 DOF 全自由度（腿 10 + 腰 1 + 颈 1 + 双臂 8）MuJoCo 仿真，独立配置于 `sim_test/MiniFull/` |
| 轮足速度通道 | 共享内存 `_SPI_TX` 新增 `dq_set` / `dq_set_servo`，TinkerV4W 轮子改走速度通道 |
| 仿真越障地形 | TinkerV4W 专用 5 组测试地形（分离丘陵 / 连续三角波 / 连续上坡 / 阶梯 / 崎岖路面） |

**改进与修复**

- `onnx::onnxClass` 支持多路输入/输出（`inVec/outVec` + `setInputShape()`），单路旧策略代码无需改动；
- `build.sh` 仅在显式传 `--robot=` / `--auto-macro` 时同步机型宏，避免手设宏被覆盖；
- `run_sim.sh` 的 Onnx 资源改为符号链接同步，替换同名 `.onnx` 后可热重载生效；
- 屏蔽 Mini 在 RL 态下的 `stand/trot` 按键沿切换，避免按 B/X 时退出 RL 或摔倒；
- `setup_x64_libs.sh` 内置 quill 静态库符号校验，避免生成空壳库导致链接失败。

### v1.0 ~ v1.1（历史版本摘要）

- v1.0：Mini 整机结构定型，10 DOF 双足平台，完成基础站立/行走 RL 策略与 MuJoCo 仿真；
- v1.1：引入手部外观件与上身自由度结构（腰 / 颈 / 双臂），完善电气走线与 BOM。

---

### v1.3 软件工程一览

| 仓库 | 职责 | 运行平台 | 主要产物 |
|------|------|----------|----------|
| `omni-rob-lab-control` | 步态规划、VMC 虚拟模型控制、RL 策略推理、关节指令下发 | ARM64 实机 / x86_64 仿真 | `control_task_arm_usbcan`、`liblite_arm64.so` |
| `omni-rob-lab-hardware` | CAN 电机驱动、IMU / 遥控 / 灵巧手 / 夹爪、共享内存、MuJoCo 仿真线程 | ARM64 实机 / x86_64 仿真 | `hardware_task_tinker_usbcan_o`、`libgripper_sdk.so` |
| `omni-rob-lab-interface` | 遥控与上位机 UDP 通信、SDK 数据转发、导航数据桥接 | ARM64 | `navigation_task_tinker_usbcan` |

### v1.3 机械与电气资料

| 资料 | 说明 |
|------|------|
| `v1.3_三维模型/*.step` / `v1.3_三维模型/*.pdf` | 头、胸、腰、胯、腿、足、手臂、耳等结构件，含外观件与藏线结构件 |
| `v1.3_BOM表/bom表.xlsx` | 结构件零件号、数量和材料 |
| `v1.3_三维模型/Odroid-C4 v29.step` | 主控板（ODROID-C4）三维模型 |
| `v1.3_三维模型/青龙nano2.0_雷神N10.step` | 激光雷达（雷神 N10）三维模型 |
| `v1.3_硬件接线图/青龙Miniv1.2整机电气原理连接图.pdf` | 整机供电、CAN 总线、传感器接线原理图 |

---

### v1.3 系统组成

```
┌─────────────────────────────────────────────────────────────┐
│                     上位机 / 遥控 / SDK                       │
│        omni-rob-lab-interface（UDP：8888 / 8889 / 9000）      │
└───────────────────────────┬─────────────────────────────────┘
                            │ UDP
┌───────────────────────────▼─────────────────────────────────┐
│               omni-rob-lab-control（运动控制）                │
│   步态调度 → VMC 解算 → RL 策略推理（ONNX）→ 关节目标下发      │
└───────────────────────────┬─────────────────────────────────┘
                            │ 共享内存 MEM_SPI（Key 0001）
                            │ 传感器反馈 ← / 控制指令 →
┌───────────────────────────▼─────────────────────────────────┐
│              omni-rob-lab-hardware（硬件抽象）                │
│   CAN×4 电机驱动 / IMU / 遥控 / 灵巧手 / 夹爪 / 超级电容        │
│   （仿真模式下由 MuJoCo 仿真线程替代真实硬件）                  │
└─────────────────────────────────────────────────────────────┘
```

- **control 与 hardware 通过共享内存解耦**：两边必须使用同一版本的 `inc/spi_node.h`，否则结构体字段错位；
- **仿真模式**：hardware 侧用 MuJoCo 物理引擎替代 CAN 电机与 IMU，control 侧代码无需修改，仅以 `SIM` 宏切换少量保护逻辑。

---

### v1.3 快速开始（仿真）

#### 环境要求

- Ubuntu 20.04+（x86_64）
- CMake ≥ 3.10、GCC / Clang
- MuJoCo ≥ 3.2（`pip3 install mujoco`）
- ONNX Runtime 1.21.x（仓库内 `loong_ctrl/third_party/` 已带 x86_64 版本，可用 `setup_x64_libs.sh` 自动准备）

#### 一键运行

```bash
# 1. 进入硬件仿真（终端 A）：启动 MuJoCo 环境
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware
bash run_sim.sh --robot=Mini

# 2. 进入运动控制（终端 B）：编译并运行 Mini 控制程序
cd v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
bash build.sh --sim --robot=Mini     # 同步机型宏 + 编译
bash run_sim.sh Mini                 # 启动控制（另开可视化时加 --no-build）
```

> 两个程序通过共享内存 `MEM_SPI` 自动握手，启动顺序不敏感。

#### 仿真操作

| 键盘 | 功能 |
|------|------|
| `1 / 2 / 3 / 4` | 遥控 A / B / X / Y（触发 Mini 手势） |
| `W / S` | 前进 / 后退（左摇杆 Y） |
| `A / D` | 左移 / 右移（左摇杆 X） |
| `← / →` | 转向（ch2） |
| `↑ / ↓` | 速度档位（ch3） |
| `J` | 开启 / 关闭虚拟遥控器 |
| `Space` | 暂停 / 继续 |
| `Esc` | 退出 |

#### 策略替换与热重载

将新的 `policy.onnx`（保持文件名不变）覆盖到 `sim_test/Mini/Onnx/`，在仿真中保持静止站立，同时按住 `A + Y` ≥ 0.3 s 即可重新加载模型，无需重启控制进程。

---

### v1.3 文档索引

| 文档 | 内容 |
|------|------|
| [v1.3_使用说明及技术文档/USAGE.md](v1.3_使用说明及技术文档/USAGE.md) | 环境准备、仿真流程、机型切换、交叉编译、实机部署、常见问题排查 |
| [v1.3_使用说明及技术文档/TECHNICAL.md](v1.3_使用说明及技术文档/TECHNICAL.md) | 系统架构、共享内存协议、RL 策略输入定义、LSTM 多路推理、硬件驱动、仿真系统、参数与开发约定 |
| [启动操作流程（PDF）](v1.3_使用说明及技术文档/青龙教具机器人启动操作流程.pdf) | 青龙教具机器人启动步骤 |
| [v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control/README.md](v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-control/README.md) | control 仓库完整说明（多机型策略规格、观测字段、手势细节） |
| [v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware/README.md](v1.3_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware/README.md) | hardware 仓库完整说明（电机类型、仿真模型、地形、虚拟遥控器） |

---

### v1.3 支持的机型（software）

| 机型 | DOF | 说明 |
|------|-----|------|
| **Mini** | 10 | 全身双足，LSTM 递归策略（本资料包主角） |
| MiniFull | 20 | Mini 全自由度仿真：腿 + 腰 + 颈 + 双臂 |
| TinkerV4 / V4W | 10 | 双足 / 轮足（轮子走速度通道） |
| TinkerV3 | 12 | 双足，另有 allobs 变体 |
| RLBoy V2 / V3 | 10 | 双足 |
| LingLoong | 14 | 灵龙基础版 |

---

### v1.3 依赖总览

| 依赖 | 版本 / 说明 |
|------|-------------|
| MuJoCo | ≥ 3.2（仿真） |
| ONNX Runtime | 1.21.x（x86_64 / aarch64 两套库） |
| libstdc++ | 需 GLIBCXX_3.4.29+（旧系统通过 LD_PRELOAD 加载 conda 版本） |
| quill | 静态库须为真实库文件（约 1.3 MB），仓库内 `setup_x64_libs.sh` 带符号校验 |
| 交叉编译 | Windows：MSYS2 Clang 22 + lld；Linux：`aarch64-linux-gnu-gcc-9` |

---

## 原版资料与使用指南

原版资料位于仓库根目录下的 `v1.0_*` 文件夹，包含 Tinker 稳定版程序、OmniBotCtrl 训练工程和 OmniBotHmi 上位机。

### 原版仓库结构

```
MiniLoong/
├── v1.0_三维模型/                 # 机械：STEP 总装 + 网盘链接
├── v1.0_硬件电路板开源资料/        # 电气：PcbDoc 与板级 BOM
├── v1.0_硬件接线图/               # 整机接线图
├── v1.0_BOM表/                    # 采购清单 PDF
├── v1.0_下位机代码/               # 硬件抽象层
│   └── Linux/
│       ├── control_task2/    # 控制主程序（Param_Lite14/Taitan14/Tinker14 参数组）
│       └── lib_files/        # 依赖库
├── v1.0_上位机/                   # 上位接口层
│   └── OmniBotHmi/           # OCU 参数、标定参考图
├── v1.0_训练代码/                 # 运动控制层
│   └── OmniBotCtrl/          # 训练 / sim2sim / 策略导出
├── v1.0_稳定版本/                 # 已编译可执行成品
│   └── V1.0/Tinker/          # control / hardware / mission / navigation + Model + Param
├── v1.0_RL_Boy_image/             # README 配图
└── LICENSE                   # Apache-2.0
```

三层软件与目录的对应关系：

| 层 | 目录 | 运行位置 | 职责 |
| --- | --- | --- | --- |
| 运动控制 | `v1.0_训练代码/OmniBotCtrl` | PC（训练）/ 板载（推理） | 策略训练、sim2sim 验证、模型导出 |
| 硬件抽象 | `v1.0_下位机代码/Linux` + `v1.0_稳定版本` | 板载 Linux（Odroid / Jetson 等） | 关节 CAN 收发、IMU 读取、状态上报 |
| 上位接口 | `v1.0_上位机/OmniBotHmi` | 手机 / PC | 遥控指令下发、参数配置、状态可视化 |

---

### 原版快速开始

#### 路线 A：纯仿真（零硬件，x86_64）

**环境要求**：Ubuntu 20.04+ / x86_64 / Python 3.8。

```bash
# 1. 克隆
git clone https://gitcode.com/openloong/MiniLoong.git
cd MiniLoong/v1.0_训练代码/OmniBotCtrl

# 2. 依赖
conda create -n miniloong python=3.8 -y && conda activate miniloong
pip install torch numpy scipy tqdm mujoco mujoco_viewer

# 3. 跑 sim2sim（Tinker 机型）
python sim2sim_tinker.py --load_model ./modelt.pt
```

带地形版本：

```bash
python sim2sim_tinker.py --load_model ./modelt.pt --terrain
```

其他机型对应 `sim2sim_tinymal.py`、`sim2sim_taitan.py`；`sim2sim_tinker_xd.py` 为头部方案变体。


#### 路线 B：实机运行（ARM64）

**环境要求**：板载计算单元（Odroid / Jetson 等 ARM64 Linux）+ 已烧录 STM32 固件 + 与上位机同网段。

```bash
# 1. 上传稳定版可执行与参数到板子（WinSCP 或 scp 均可）
scp -r v1.0_稳定版本/V1.0/Tinker/* odroid@<板子IP>:/home/odroid/Tinker/

# 2. 在板子上自启动（写入 rc.local）
```

```bash
sleep 5
sudo /home/odroid/Tinker/hardware_task_tinker2 &
sleep 1
sudo /home/odroid/Tinker/mission_task &
sleep 1
sudo /home/odroid/Tinker/navigation_task_tinker2 &
sleep 1
```

#### 路线 C：训练自己的策略

```bash
cd v1.0_训练代码/OmniBotCtrl

# 1. 训练（需 Isaac Gym + NVIDIA GPU）
#    先在 global_config.py 设置 ROBOT_SEL / GAIT_SEL
python train.py

# 2. 回放并导出策略（先改 global_config.py 的 PLAY_DIR 指向自己的 checkpoint）
python play.py

# 3. 导出部署库
python pt2onnx.py     # → ONNX
python pt2tvm.py      # → TVM 可执行库
```

---

### 原版硬件资料

| 资料 | 位置 | 说明 |
| --- | --- | --- |
| 整机三维模型 | `v1.0_三维模型/整机下半身 - urdf全自由度.STEP` | 下半身全自由度 STEP |
| 完整模型网盘 | `v1.0_三维模型/三维模型百度云下载地址.txt` | 含上半身与打印件 |
| 采购清单 | `v1.0_BOM表/RL_Boy.pdf` | 完整 BOM，含型号与价格 |
| 主板 / 调试板 / 下载板 / ExtCAN / 电源板 | `v1.0_硬件电路板开源资料/*.PcbDoc` | 原理图与 PCB |
| 板级物料 | `v1.0_硬件电路板开源资料/*.xls` | corev1 / corev2 / debugV2 / extcan |
| 整机接线图 | `v1.0_硬件接线图/硬件接线图.png` | 电源与 CAN 走线 |

<img src="v1.0_硬件接线图/硬件接线图.png" width="720" alt="硬件接线图">

整机 BOM 以 3D 打印件与碳纤维板为主，便于 DIY 与加工。主要器件（完整清单见 `v1.0_BOM表/RL_Boy.pdf`）：

| 器件 | 型号 / 规格 | 数量 | 单价（元） |
| --- | --- | --- | --- |
| 关节电机 6006 | 大扭矩无刷 | 4 | 799 |
| 关节电机 8006 | 大扭矩无刷 | 6 | 1009 |
| 关节电机 3507 | 达妙 | 8 | 300 |
| 机器人主控 | — | 1 | 899 |
| 高性能 IMU | — | 1 | 900 |
| 电池 | 6S 24V 7Ah（38-70-110mm） | 1 | 199 |
| 路由器 | 单网口 + PFC 天线 | 1 | 82 |
| OLED | — | 1 | 32 |
| USB 摄像头 | — | 2 | 134 |
| 分电板 | — | 1 | 200 |
| 碳纤维切割件 / 铝合金加工件 / 3D 打印件 | — | 各 1 套 | 询价 |

---

### 原版整机配置

#### 网络

- Wi-Fi 名称：`Tinker-2.4G-<编号>`
- 默认密码：`11111111`（**上机前请务必修改**）

#### 电机 CAN ID

**左腿**（STM32-Core CAN1）

| 关节 | 电机型号 | CAN ID |
| --- | --- | --- |
| 髋侧摆 | 6006 | 1 |
| 髋外展 | 8006 | 2 |
| 大腿 | 8006 | 3 |
| 小腿 | 8006 | 4 |
| 踝 | 6006 | 5 |
| 腰部 | 6006 | 6 |
| 头部偏航 | 3507 | 7 |

**右腿**（STM32-Core CAN2）

| 关节 | 电机型号 | CAN ID |
| --- | --- | --- |
| 髋侧摆 | 6006 | 1 |
| 髋外展 | 8006 | 2 |
| 大腿 | 8006 | 3 |
| 小腿 | 8006 | 4 |
| 踝 | 6006 | 5 |

**左臂 / 右臂**（CAN1 / CAN2，3507）

| 关节 | 电机型号 | CAN ID |
| --- | --- | --- |
| 肩 1 | 3507 | 1 |
| 肩 2 | 3507 | 2 |
| 肘 | 3507 | 3 |
| 腕 | 3507 | 4 |

#### 上位机配置

通过 USB 连接 Core 与 ExtCAN 板，按配置图勾选电机反向与电机型号，各电机用达妙上位机单独写入 CAN_ID。

- HMI Core 配置参考：<img src="v1.0_RL_Boy_image/3.png" width="420" alt="HMI Core 配置">
- HMI ExtCAN 配置参考：<img src="v1.0_RL_Boy_image/4.png" width="420" alt="HMI ExtCAN 配置">

#### 固件升级

1. STM32 固件：`extcan.hex`（2025-07-14 版）。<!-- TODO(维护者)：补充固件文件在仓库内的实际路径 -->
2. 板载系统与参数：通过 WinSCP 覆盖 Odroid 内 `/home/odroid/Tinker/`。
3. 修改 `rc.local` 保证自启动顺序（见路线 B）。

---

### 原版已知问题

1. **`global_config.py` 的 `PLAY_DIR` 是作者本机绝对路径**，训练回放前必须改成自己的 checkpoint 路径。
2. **仓库未附 `modelt.pt`**，仿真前需确认权重来源（见路线 A 的 TODO）。
3. **图片外链依赖上游 GitHub 仓库**：本仓库已提供 `v1.0_RL_Boy_image/`，README 请使用本地相对路径，避免上游变动导致图片失效。
4. **`update1.sh` / `update2.sh` 含明文 IP 与密码**，仅作示例，请勿直接用于生产网络。
5. 仓库内混有 `__pycache__`、`MUJOCO_LOG.TXT`、`wandb/` 等运行产物，可按需清理。

---

### 原版技术文档

完整图文教程、装配指导、固件升级说明维护在飞书知识库：

- 📘 [RL-Boy 项目介绍（飞书）](https://hcn64ij2s2xr.feishu.cn/wiki/EKkhwVXq4ip1C3ks36fc7MlInZg)


---

## 许可证

本项目采用 [Apache License 2.0](LICENSE) 开源。商用请保留版权与许可声明。

- 软件部分以各子仓库内附带的 LICENSE / 许可证文件为准（`omni-rob-lab-hardware/LICENSE`）。
- 机械工程图与电气原理图供学习、复现与二次开发参考；复现整机时请遵守所选电机、电池、雷达等第三方器件的原厂规范。
- 本资料包按"现状"提供，作者不对因使用本资料造成的设备损坏或人身伤害承担责任。**实机调试请在安全支架/吊装保护下进行**。

---

## 致谢

感谢 OpenLoong 开源社区与所有提交 Issue、PR 的开发者。如果这个项目对你有帮助，欢迎 Star ⭐ 与提交 PR。

感谢 Omni-Rob-Lab 团队及各开源项目（MuJoCo、ONNX Runtime、Eigen、qpOASES、yaml-cpp、quill、RBDL）的支持。
