# MiniLoong 青龙 Mini · RL-Boy 强化小子

> 全栈开源的小型人形机器人：22 自由度、80cm 身高，跑得通端到端 RL 步态 + VLA 操作，整机以 3D 打印件与碳纤维板为主，适合教育与二次开发。

[![Version](https://img.shields.io/badge/version-v1.3.0-red)](https://gitcode.com/openloong/MiniLoong/releases)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![DOF](https://img.shields.io/badge/DOF-22-orange)]()
[![Height](https://img.shields.io/badge/height-55cm-lightgrey)]()

<img width="271.5" height="362" alt="mini粉白打招呼 - 副本" src="https://github.com/user-attachments/assets/1d984843-03c1-4811-8f57-eff28227e9eb" />



---

## 最新版本 v1.3.0

> **2026-11-30 发布** · [📦 Release 详情](https://gitcode.com/openloong/MiniLoong/releases/tag/v1.3.0) · [⬇️ 下载完整资料包](https://gitcode.com/openloong/MiniLoong/releases/download/v1.3.0/MiniLoong_v1.3.0.zip)（377.6 MB） · [全部版本](https://gitcode.com/openloong/MiniLoong/releases)

本次发布青龙 Mini v1.3 的完整软硬件资料，包含整机机械结构、硬件电气原理，以及「运动控制 / 硬件抽象 / 上位接口」三层软件。

| 发布项 | 内容 | 仓库位置 |
| --- | --- | --- |
| 整机机械结构 | STEP 总装（下半身全自由度）、URDF | `三维模型/` |
| 硬件电气原理 | 主控 / 调试 / 下载 / ExtCAN / 电源板 PcbDoc + BOM | `硬件电路板开源资料/` |
| 运动控制 | 训练、sim2sim、策略导出全链路 | `训练代码/OmniBotCtrl/` |
| 硬件抽象 | 板上 Linux 控制程序（含 14 自由度参数组） | `下位机代码/Linux/` |
| 上位接口 | OCU 遥控上位机与参数 | `上位机/OmniBotHmi/` |
| 可执行成品 | 已编译的 control / hardware / mission / navigation 任务 | `稳定版本/V1.0/Tinker/` |

**资产校验**

```
MiniLoong_v1.3.0.zip
sha256: f39c11812f0b725e1904d43f93e5dd425b37a5cb30903b403f3238a7034eb410
size:   377.6 MB
```

> ⚠️ 机械 / 电气大文件只随 Release 资产分发，`git clone` 拿不到完整资料。需要实物复刻请下载上面的 zip。

**历史版本**

| 版本 | 时间 | 说明 |
| --- | --- | --- |
| v1.3.0 | 2026-11-30 | 完整软硬件资料整合发布 |
| v1.2.0 | 2026-11-17 | 与 v1.3.0 指向同一提交，以资产差异为主 |
| v1.0.0 | 2025-12-17 | 首个公开版本：URDF 对齐实机、训练架构重构、新增头部方案、嵌入式升级 OmniRobLab V1.0 |


---

## 目录

- [最新版本 v1.3.0](#最新版本-v130)
- [项目简介](#项目简介)
- [仓库结构](#仓库结构)
- [快速开始](#快速开始)
  - [路线 A：纯仿真（零硬件，x86_64）](#路线-a纯仿真零硬件x86_64)
  - [路线 B：实机运行（ARM64）](#路线-b实机运行arm64)
  - [路线 C：训练自己的策略](#路线-c训练自己的策略)
- [硬件资料](#硬件资料)
- [整机配置](#整机配置)
- [已知问题](#已知问题)
- [技术文档](#技术文档)
- [许可证](#许可证)

---

## 项目简介

RMiniLoong，中文名「青龙 Mini」是一个小型开源机器人项目，也是一台全栈开源的小型人形机器人。它以跑通端到端强化学习算法为核心，拥有 22 个自由度，包含腰部、双臂与头部。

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

## 仓库结构

```
MiniLoong/
├── 三维模型/                 # 机械：STEP 总装 + 网盘链接
├── 硬件电路板开源资料/        # 电气：PcbDoc 与板级 BOM
├── 硬件接线图/               # 整机接线图
├── BOM表/                    # 采购清单 PDF
├── 下位机代码/               # 硬件抽象层
│   └── Linux/
│       ├── control_task2/    # 控制主程序（Param_Lite14/Taitan14/Tinker14 参数组）
│       └── lib_files/        # 依赖库
├── 上位机/                   # 上位接口层
│   └── OmniBotHmi/           # OCU 参数、标定参考图
├── 训练代码/                 # 运动控制层
│   └── OmniBotCtrl/          # 训练 / sim2sim / 策略导出
├── 稳定版本/                 # 已编译可执行成品
│   └── V1.0/Tinker/          # control / hardware / mission / navigation + Model + Param
├── RL_Boy_image/             # README 配图
└── LICENSE                   # Apache-2.0
```

三层软件与目录的对应关系：

| 层 | 目录 | 运行位置 | 职责 |
| --- | --- | --- | --- |
| 运动控制 | `训练代码/OmniBotCtrl` | PC（训练）/ 板载（推理） | 策略训练、sim2sim 验证、模型导出 |
| 硬件抽象 | `下位机代码/Linux` + `稳定版本` | 板载 Linux（Odroid / Jetson 等） | 关节 CAN 收发、IMU 读取、状态上报 |
| 上位接口 | `上位机/OmniBotHmi` | 手机 / PC | 遥控指令下发、参数配置、状态可视化 |

---

## 快速开始

### 路线 A：纯仿真（零硬件，x86_64）

**环境要求**：Ubuntu 20.04+ / x86_64 / Python 3.8。

```bash
# 1. 克隆
git clone https://gitcode.com/openloong/MiniLoong.git
cd MiniLoong/训练代码/OmniBotCtrl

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


### 路线 B：实机运行（ARM64）

**环境要求**：板载计算单元（Odroid / Jetson 等 ARM64 Linux）+ 已烧录 STM32 固件 + 与上位机同网段。

```bash
# 1. 上传稳定版可执行与参数到板子（WinSCP 或 scp 均可）
scp -r 稳定版本/V1.0/Tinker/* odroid@<板子IP>:/home/odroid/Tinker/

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

### 路线 C：训练自己的策略

```bash
cd 训练代码/OmniBotCtrl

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

## 硬件资料

| 资料 | 位置 | 说明 |
| --- | --- | --- |
| 整机三维模型 | `三维模型/整机下半身 - urdf全自由度.STEP` | 下半身全自由度 STEP |
| 完整模型网盘 | `三维模型/三维模型百度云下载地址.txt` | 含上半身与打印件 |
| 采购清单 | `BOM表/RL_Boy.pdf` | 完整 BOM，含型号与价格 |
| 主板 / 调试板 / 下载板 / ExtCAN / 电源板 | `硬件电路板开源资料/*.PcbDoc` | 原理图与 PCB |
| 板级物料 | `硬件电路板开源资料/*.xls` | corev1 / corev2 / debugV2 / extcan |
| 整机接线图 | `硬件接线图/硬件接线图.png` | 电源与 CAN 走线 |

<img src="硬件接线图/硬件接线图.png" width="720" alt="硬件接线图">

整机 BOM 以 3D 打印件与碳纤维板为主，便于 DIY 与加工。主要器件（完整清单见 `BOM表/RL_Boy.pdf`）：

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

## 整机配置

### 网络

- Wi-Fi 名称：`Tinker-2.4G-<编号>`
- 默认密码：`11111111`（**上机前请务必修改**）

### 电机 CAN ID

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

### 上位机配置

通过 USB 连接 Core 与 ExtCAN 板，按配置图勾选电机反向与电机型号，各电机用达妙上位机单独写入 CAN_ID。

- HMI Core 配置参考：<img src="RL_Boy_image/3.png" width="420" alt="HMI Core 配置">
- HMI ExtCAN 配置参考：<img src="RL_Boy_image/4.png" width="420" alt="HMI ExtCAN 配置">

### 固件升级

1. STM32 固件：`extcan.hex`（2025-07-14 版）。<!-- TODO(维护者)：补充固件文件在仓库内的实际路径 -->
2. 板载系统与参数：通过 WinSCP 覆盖 Odroid 内 `/home/odroid/Tinker/`。
3. 修改 `rc.local` 保证自启动顺序（见路线 B）。

---

## 已知问题

1. **`global_config.py` 的 `PLAY_DIR` 是作者本机绝对路径**，训练回放前必须改成自己的 checkpoint 路径。
2. **仓库未附 `modelt.pt`**，仿真前需确认权重来源（见路线 A 的 TODO）。
3. **图片外链依赖上游 GitHub 仓库**：本仓库已提供 `RL_Boy_image/`，README 请使用本地相对路径，避免上游变动导致图片失效。
4. **`update1.sh` / `update2.sh` 含明文 IP 与密码**，仅作示例，请勿直接用于生产网络。
5. 仓库内混有 `__pycache__`、`MUJOCO_LOG.TXT`、`wandb/` 等运行产物，可按需清理。

---

## 技术文档

完整图文教程、装配指导、固件升级说明维护在飞书知识库：

- 📘 [RL-Boy 项目介绍（飞书）](https://hcn64ij2s2xr.feishu.cn/wiki/EKkhwVXq4ip1C3ks36fc7MlInZg)


---

## 许可证

本项目采用 [Apache License 2.0](LICENSE) 开源。商用请保留版权与许可声明。


---

## 致谢

感谢 OpenLoong 开源社区与所有提交 Issue、PR 的开发者。如果这个项目对你有帮助，欢迎 Star ⭐ 与提交 PR。

