# Panthera-HT V2 LeRobot Integration

[![中文](https://img.shields.io/badge/lang-简体中文-red.svg)](#中文)[![en](https://img.shields.io/badge/lang-English-blue.svg)](#english)

<a id="中文"></a>

> [!IMPORTANT]
> **SDK 版本说明**：本仓库仅适配 **Panthera-HT V2 新电机 SDK**（[Panthera-HT-V2_SDK](https://github.com/HighTorque-Robotics/Panthera-HT-V2_SDK)，基于 `Panthera_lib 2.0.0` 与 `hightorque_robot 6.1.1`）。
> 如果你使用的是**旧版本 SDK**（`Panthera-HT_SDK`），请前往旧版适配仓库 👉 **[https://github.com/HighTorque-Robotics/Panthera-HT_lerobot](https://github.com/HighTorque-Robotics/Panthera-HT_lerobot)**。

Panthera-HT V2 LeRobot Integration 是搭载 V2 新电机的 Panthera-HT 机械臂接入 LeRobot 框架的示例与适配工程，用于遥操作、拖动示教、数据采集、模仿学习训练和策略评估。项目保留原生 `lerobot/` 框架源码，并在 `Panthera-HT-V2_robot_lerobot/` 中提供进程隔离的 Panthera-HT V2 机器人适配插件。

### 项目结构

```text
Panthera-HT-V2_lerobot/
├── lerobot/                            # LeRobot v0.7.0 上游框架源码
├── Panthera-HT-V2_robot_lerobot/       # Panthera-HT V2 机器人适配插件包
│   ├── src/lerobot_robot_panthera_v2/  # 主从臂、双臂设备接口、子进程桥接与自检工具
│   ├── tests/                          # 模拟电机与离线集成测试
│   ├── README.md                       # V2 详细配置、双臂与安全说明文档
│   └── pyproject.toml                  # Python 包元数据与命令行入口
├── LICENSE                             # MIT 许可证
└── README.md
```

### Panthera-HT V2 适配内容

- `panthera_v2_follower`: Panthera-HT V2 单从臂机器人接口，用于遥操作、拖动示教采集、轨迹回放和策略评估。
- `panthera_v2_leader`: Panthera-HT V2 单主臂遥操作接口，用于主从示教采集。
- `panthera_v2_dual_follower`: Panthera-HT V2 双从臂控制接口（先左后右，键名前缀 `left_` / `right_`），适合双臂协同任务。
- `panthera_v2_dual_leader`: Panthera-HT V2 双主臂遥操作接口，配合双从臂进行协同示教采集。
- `panthera-v2-check`: 离线环境与配置自检工具，无需连接硬件即可校验底层驱动 wheel、URDF 动力学模型、CAN 端口/电机 ID 与动作维度。

### 环境要求

- 操作系统：Linux（插件子进程会按当前解释器版本与 CPU 架构从 V2 SDK 的 `panthera_python/motor_whl/` 自动加载匹配的 `hightorque_robot 6.1.1` wheel）。
- 项目内的 LeRobot 基于上游 `v0.7.0`（`410c095`），要求独立的 Python 3.12 或更高版本环境。
- [Panthera-HT-V2_SDK](https://github.com/HighTorque-Robotics/Panthera-HT-V2_SDK) 默认与本仓库并行放置（其他目录布局可通过环境变量 `PANTHERA_V2_SDK_ROOT` 或命令行 `--robot.sdk_root` / `--teleop.sdk_root` 指定）。
- 机器人参数文件默认相对于 `../Panthera-HT-V2_SDK/panthera_python/` 查找（如 `robot_param/Follower.yaml`、`robot_param/Leader.yaml`）。
- 如需接入 RealSense 相机，需安装好 RealSense 驱动与 `pyrealsense2`。

期望目录结构：

```text
project/
├── Panthera-HT-V2_lerobot/
└── Panthera-HT-V2_SDK/
```

### 安装

> **注意**：请勿将 `Panthera-HT-V2_SDK/requirements.txt`（要求 `numpy<2`）直接安装到 LeRobot 环境中；安装与运行时建议保持 `export PYTHONNOUSERSITE=1`，避免用户目录下的旧版 NumPy 干扰。

```bash
conda create -n lerobot-v2 python=3.12 pip
conda activate lerobot-v2
export PYTHONNOUSERSITE=1

cd Panthera-HT-V2_lerobot
python -m pip install -e "./lerobot[core_scripts,training]" -e "./Panthera-HT-V2_robot_lerobot[sdk,test]"

# 如需使用 RealSense 相机，额外安装：
python -m pip install pyrealsense2
```

离线自检（不连接硬件，核对驱动版本、URDF 与关节顺序）：

```bash
panthera-v2-check
panthera-v2-check --param-path robot_param/Leader.yaml
python -m pytest -q Panthera-HT-V2_robot_lerobot/tests
```

验证 RealSense 相机（可选）：

```bash
lerobot-find-cameras realsense
```

### 快速使用

> **实机操作前必读**：以下命令会连接真实机械臂。启动前请确认电机顺序、零点、限位、主从初始姿态一致，机械臂有可靠支撑且可随时急停。连接时从臂以当前姿态为初始目标（不自动回零），单步目标与反馈关节角偏差超过 `0.35 rad`（约 20°）时将拒绝执行。

主从遥操作测试：

```bash
lerobot-teleoperate \
  --robot.type=panthera_v2_follower \
  --teleop.type=panthera_v2_leader
```

配置相机（可选，未配置时默认仅采集关节状态；可通过环境变量或 `--robot.cameras` 指定 RealSense 序列号）：

```bash
export HTSTATION_CAMERA_MAPPING='{"front":"替换为真实相机序列号"}'
```

主从模式数据采集：

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --teleop.type=panthera_v2_leader \
  --dataset.repo_id=local/panthera_v2_demo \
  --dataset.single_task="panthera_v2_demo_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=30 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

单臂重力补偿拖动示教采集（省略 `--teleop.type` 且不指定策略即可启用拖动示教，需确保 YAML 中 `torque_kp` 为 `0`）：

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --dataset.repo_id=local/panthera_v2_teaching_demo \
  --dataset.single_task="manual_teaching_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=20 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

数据集轨迹回放：

```bash
lerobot-replay \
  --robot.type=panthera_v2_follower \
  --dataset.repo_id=local/panthera_v2_demo \
  --dataset.episode=0
```

训练 ACT 策略：

```bash
lerobot-train \
  --dataset.repo_id=local/panthera_v2_demo \
  --policy.type=act \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/panthera_v2_act \
  --trackio.enable=false \
  --batch_size=4 \
  --steps=50000 \
  --save_freq=10000 \
  --log_freq=100
```

策略评估：

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --policy.path=outputs/train/panthera_v2_act/checkpoints/050000/pretrained_model \
  --dataset.repo_id=local/eval_panthera_v2_act \
  --dataset.single_task="eval_task" \
  --dataset.num_episodes=5 \
  --dataset.episode_time_s=30 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

更多关于**双臂配置**、**跨 Python 环境调用 V2 SDK（`PANTHERA_V2_PYTHON`）**、**夹爪映射参数**与**安全保护机制**的详细说明，请参阅 [Panthera-HT-V2_robot_lerobot/README.md](Panthera-HT-V2_robot_lerobot/README.md)。

---

# Panthera-HT V2 LeRobot Integration

[![en](https://img.shields.io/badge/lang-English-blue.svg)](#english)[![中文](https://img.shields.io/badge/lang-简体中文-red.svg)](#中文)

<a id="english"></a>

> [!IMPORTANT]
> **SDK Version Notice**: This repository only supports the **Panthera-HT V2 motor SDK** ([Panthera-HT-V2_SDK](https://github.com/HighTorque-Robotics/Panthera-HT-V2_SDK), powered by `Panthera_lib 2.0.0` and `hightorque_robot 6.1.1`).
> If you are using the **legacy SDK** (`Panthera-HT_SDK`), please visit **[https://github.com/HighTorque-Robotics/Panthera-HT_lerobot](https://github.com/HighTorque-Robotics/Panthera-HT_lerobot)** instead.

Panthera-HT V2 LeRobot Integration connects Panthera-HT robotic arms equipped with V2 motors to the LeRobot framework for teleoperation, gravity-compensated kinesthetic teaching, data collection, imitation learning, and policy evaluation. The repository bundles the upstream `lerobot/` (`v0.7.0`) source tree and provides an isolated Panthera-HT V2 adapter plugin under `Panthera-HT-V2_robot_lerobot/`.

### Project Layout

```text
Panthera-HT-V2_lerobot/
├── lerobot/                            # Bundled LeRobot v0.7.0 framework source
├── Panthera-HT-V2_robot_lerobot/       # Panthera-HT V2 adapter plugin package
│   ├── src/lerobot_robot_panthera_v2/  # Single/dual arm devices, subprocess bridge, and checker
│   ├── tests/                          # Mock motor worker and offline integration tests
│   ├── README.md                       # Detailed V2 adapter guide & safety notes
│   └── pyproject.toml                  # Python package metadata and CLI entrypoints
├── LICENSE                             # MIT License
└── README.md
```

### Panthera-HT V2 Adapters

- `panthera_v2_follower`: single follower robot interface for teleoperation, kinesthetic teaching, trajectory replay, and policy evaluation.
- `panthera_v2_leader`: single leader teleoperation interface for leader-follower demonstrations.
- `panthera_v2_dual_follower`: dual follower robot interface (`left_` and `right_` prefixes) for bimanual tasks.
- `panthera_v2_dual_leader`: dual leader teleoperation interface for bimanual leader-follower data collection.
- `panthera-v2-check`: offline verification CLI that validates the `6.1.1` driver wheel, URDF kinematics/gravity model, CAN port / motor IDs, and action names without connecting to hardware.

### Requirements

- OS: Linux (each V2 device runs in an isolated subprocess that dynamically loads the matching `hightorque_robot 6.1.1` wheel from `panthera_python/motor_whl/` in the V2 SDK).
- Bundled LeRobot is based on upstream `v0.7.0` (`410c095`) and requires an isolated Python 3.12+ environment.
- [Panthera-HT-V2_SDK](https://github.com/HighTorque-Robotics/Panthera-HT-V2_SDK) should be placed next to this repository by default (or specified via `PANTHERA_V2_SDK_ROOT` / `--robot.sdk_root` / `--teleop.sdk_root`).
- Robot parameter files are resolved relative to `../Panthera-HT-V2_SDK/panthera_python/` by default (e.g., `robot_param/Follower.yaml` and `robot_param/Leader.yaml`).
- RealSense camera drivers and `pyrealsense2` if using Intel RealSense cameras.

Expected layout:

```text
project/
├── Panthera-HT-V2_lerobot/
└── Panthera-HT-V2_SDK/
```

### Installation

> **Note**: Do not install `Panthera-HT-V2_SDK/requirements.txt` (which pins `numpy<2`) directly into the LeRobot environment. Keep `export PYTHONNOUSERSITE=1` set so user-site NumPy 1.x packages do not shadow LeRobot's NumPy 2.x.

```bash
conda create -n lerobot-v2 python=3.12 pip
conda activate lerobot-v2
export PYTHONNOUSERSITE=1

cd Panthera-HT-V2_lerobot
python -m pip install -e "./lerobot[core_scripts,training]" -e "./Panthera-HT-V2_robot_lerobot[sdk,test]"

# Optional: install pyrealsense2 if using RealSense cameras
python -m pip install pyrealsense2
```

Run offline verification (does not connect to hardware):

```bash
panthera-v2-check
panthera-v2-check --param-path robot_param/Leader.yaml
python -m pytest -q Panthera-HT-V2_robot_lerobot/tests
```

Check RealSense cameras (optional):

```bash
lerobot-find-cameras realsense
```

### Quick Start

> **Hardware Safety**: The commands below connect to physical arms. Verify motor ordering, zero offsets, joint limits, and leader/follower pose alignment beforehand, and ensure the arm is supported with an accessible E-stop. On connection, the follower holds its current pose (no automatic homing) and rejects any joint step exceeding `0.35 rad` (~20°) from live feedback.

Leader-follower teleoperation:

```bash
lerobot-teleoperate \
  --robot.type=panthera_v2_follower \
  --teleop.type=panthera_v2_leader
```

Configure cameras (optional; no cameras are attached by default unless `HTSTATION_CAMERA_MAPPING` or `--robot.cameras` is set):

```bash
export HTSTATION_CAMERA_MAPPING='{"front":"YOUR_REALSENSE_SERIAL"}'
```

Leader-follower data collection:

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --teleop.type=panthera_v2_leader \
  --dataset.repo_id=local/panthera_v2_demo \
  --dataset.single_task="panthera_v2_demo_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=30 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

Single-arm kinesthetic teaching (omit `--teleop.type` without a policy to enable ~100 Hz gravity-compensated teaching; requires `torque_kp` set to `0` in YAML):

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --dataset.repo_id=local/panthera_v2_teaching_demo \
  --dataset.single_task="manual_teaching_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=20 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

Replay a recorded episode:

```bash
lerobot-replay \
  --robot.type=panthera_v2_follower \
  --dataset.repo_id=local/panthera_v2_demo \
  --dataset.episode=0
```

Train an ACT policy:

```bash
lerobot-train \
  --dataset.repo_id=local/panthera_v2_demo \
  --policy.type=act \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/panthera_v2_act \
  --trackio.enable=false \
  --batch_size=4 \
  --steps=50000 \
  --save_freq=10000 \
  --log_freq=100
```

Evaluate a trained policy:

```bash
lerobot-record \
  --robot.type=panthera_v2_follower \
  --policy.path=outputs/train/panthera_v2_act/checkpoints/050000/pretrained_model \
  --dataset.repo_id=local/eval_panthera_v2_act \
  --dataset.single_task="eval_task" \
  --dataset.num_episodes=5 \
  --dataset.episode_time_s=30 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

For **dual-arm configuration**, **using a separate SDK Python interpreter (`PANTHERA_V2_PYTHON`)**, **leader gripper scaling**, and **fault/brake behavior**, see [Panthera-HT-V2_robot_lerobot/README.md](Panthera-HT-V2_robot_lerobot/README.md).
