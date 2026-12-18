# Panthera-HT V2 × LeRobot

独立的 LeRobot 0.7 插件，适配 Linux 上的 `Panthera_lib 2.0.0` 与 `hightorque_robot 6.1.1`。本插件使用本仓库的 LeRobot 源码和独立的 V2 SDK。

## 安装与离线检查

首次安装请按[项目说明](../README.md)创建独立环境。已有本仓库 LeRobot 的 Python 3.12 环境时，在仓库根目录执行：

```bash
conda activate lerobot-v2
export PYTHONNOUSERSITE=1
export PANTHERA_V2_SDK_ROOT="$(realpath ../Panthera-HT-V2_SDK)"
python -m pip install -e './Panthera-HT-V2_robot_lerobot[sdk]'
panthera-v2-check
panthera-v2-check --param-path robot_param/Leader.yaml
```

如果环境里已经装好 NumPy 2、Pinocchio（包名 `pin`）、PyYAML、SciPy 和本地 LeRobot，也可用 `python -m pip install --no-deps -e ./Panthera-HT-V2_robot_lerobot`。`PYTHONNOUSERSITE=1` 避免用户目录的 NumPy 1.x 覆盖 LeRobot 自带的 NumPy 2.x。

`panthera-v2-check` 只加载驱动、解析 YAML、构建 URDF 模型和计算重力，不创建硬件对象。标准输出是 JSON，SDK 日志走标准错误。核对 `driver`、`numpy`、`arms` 下的 CAN 端口/电机 ID 和 `action_names`。可编辑安装默认查找与本仓库并列的 `Panthera-HT-V2_SDK/`，其他布局请显式设置路径。

### 环境选择

默认使用启动 LeRobot 的 Python。SDK 自带的 `requirements.txt` 仍要求 `numpy<2`，不要将它直接安装到 LeRobot 环境。以下是本机通过模拟电机测试的组合：

| 运行 SDK 的环境 | Python | NumPy | pin |
| --- | --- | --- | --- |
| `lerobot-v2`（推荐配置） | 3.12 | 2.2.6 | 4.1.0 |
| `panthera-v2` | 3.10 | 1.26.4 | 2.7.0 |

如需单独指定 SDK 环境，设置 `PANTHERA_V2_PYTHON` 为解释器绝对路径，或仅对检查命令使用 `panthera-v2-check --sdk-python "$HOME/miniconda/envs/panthera-v2/bin/python"`。LeRobot 仍在原环境运行。命令行 `--robot.sdk_root`、`--robot.sdk_python`（主臂用 `--teleop.*`）优先于环境变量。

底层驱动连接失败时可能直接退出进程。每个 V2 设备使用独立子进程，按解释器和 CPU 架构从指定 SDK 的 `panthera_python/motor_whl/` 临时加载匹配的 6.1.1 wheel。缺少 wheel 或版本不符时直接报错。无需修改 `PYTHONPATH`、安装 V2 wheel 到全局或复制 SDK 代码。

## 设备与数据

| LeRobot 类型 | 配置（相对 SDK 的 `panthera_python/` 或绝对路径） |
| --- | --- |
| `panthera_v2_follower` | `--robot.param_path=robot_param/Follower.yaml` |
| `panthera_v2_leader` | `--teleop.param_path=robot_param/Leader.yaml` |
| `panthera_v2_dual_follower` | `--robot.left_param_path` 必填，`--robot.right_param_path` 默认 `robot_param/Follower.yaml` |
| `panthera_v2_dual_leader` | `--teleop.left_param_path` 必填，`--teleop.right_param_path` 默认 `robot_param/Leader.yaml` |

- 状态和动作以弧度表示，按 URDF 链顺序为 `joint1.pos` 至 `joint6.pos`。`robot.gripper_installed: true` 时追加 `gripper.pos`。电机按参数文件中 CAN 端口和电机的书写顺序匹配，`name` 仅用于显示。主从两侧应有相同的关节和夹爪配置。主臂夹爪按 SDK 示例映射为 `(读数 + gripper_offset) * gripper_scale`，默认 `0.39` 和 `4.5`，由 `--teleop.*` 调整。不提供双向力反馈。
- 双臂先左后右，键名前缀分别为 `left_` 和 `right_`。SDK 未提供独立左臂配置，请为每个物理臂指定正确的 YAML、`robot.param_file` 和独占的 `canport_id`。可先运行 `panthera-v2-check --left-param-path /实际路径/Left.yaml --param-path robot_param/Follower.yaml`。端口锁仅在本插件的 V2 进程间生效。
- 默认无相机。可设置 `HTSTATION_CAMERA_MAPPING='{"front":"真实序列号"}'`（RealSense 640×480、30 fps）或显式传入 `--robot.cameras`。开启 `use_depth` 时另有 `<名称>_depth`，形状为 H×W×1。训练和回放前核对动作名称、顺序、单位和相机配置，不能仅凭维度相同认定旧策略可用。

## 使用

以下命令会连接硬件。请先核对电机顺序、零点、限位、主从姿态和夹爪映射，保证机械臂有支撑并可以急停。连接时从臂以当前位置为初始目标，不自动回零、对齐或校准。断开或可处理的错误发生时尝试调用 SDK 的 `set_brake()`；阻尼制动不能保证悬停，通信中断或原生进程异常退出时也无法保证指令送达。

```bash
lerobot-teleoperate --robot.type=panthera_v2_follower --teleop.type=panthera_v2_leader

lerobot-record --robot.type=panthera_v2_follower --teleop.type=panthera_v2_leader \
  --dataset.repo_id=local/panthera_v2_demo --dataset.single_task=demo \
  --dataset.root="$PWD/panthera_v2_demo" --dataset.num_episodes=1 \
  --dataset.push_to_hub=false --play_sounds=false

lerobot-replay --robot.type=panthera_v2_follower --dataset.episode=0 \
  --dataset.repo_id=local/panthera_v2_demo --dataset.root="$PWD/panthera_v2_demo"
```

采集时省略 `--teleop.type` 且不指定策略，即启用重力补偿拖动示教。主臂和拖动模式要求 YAML 中 `torque_kp` 及已安装夹爪的 `gripper_torque_kp` 为零。控制进程以约 100 Hz 更新重力补偿；位置模式超过 0.5 秒没有新动作会重新以当时的实测位置为目标。任一臂关节（不含夹爪）的目标与当前反馈相差超过 0.35 rad（约 20°）时拒绝执行；检测到反馈停更、故障或无效命令时终止本次连接。双臂发送前一起校验，但实际发送有先后，并非硬件同步。

## 离线测试

```bash
python -m pytest -q Panthera-HT-V2_robot_lerobot/tests
```

需要 pytest。集成测试用模拟电机替换底层 `Robot`，保留真实的 SDK、参数解析、URDF 和动力学，找不到 SDK 时跳过；不打开 CAN 或相机。NumPy 2 结果只覆盖上述离线路径，实机时序、电机响应及力矩仍需验证。SDK 自带底层接口测试要求的 `Motor.set_state_query` 在测试的 6.1.1 wheel 中缺失（NumPy 1 和 2 均如此）；该插件使用 `Robot.request_motor_state`，不调用这个缺失的方法。
