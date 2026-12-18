# Panthera-HT V2 × LeRobot

本项目只适配 **Panthera-HT V2 新电机**，使用 `Panthera_lib 2.0.0` 和 `hightorque_robot 6.1.1`。仓库自带项目使用的 LeRobot 0.7 源码、V2 适配和离线测试。厂商 SDK 单独获取。

```text
project/
├── Panthera-HT-V2_lerobot/          # 本仓库
│   ├── lerobot/                     # 本项目使用的 LeRobot 源码
│   └── Panthera-HT-V2_robot_lerobot/ # 主臂、从臂、双臂与相机适配
└── Panthera-HT-V2_SDK/              # 厂商 V2 SDK
    └── panthera_python/             # scripts、motor_whl、robot_param 与 URDF
```

## 安装与检查

在 Linux 上从本仓库根目录执行，使用独立的 Python 3.12 环境：

```bash
conda create -n lerobot-v2 python=3.12 pip
conda activate lerobot-v2
export PYTHONNOUSERSITE=1
python -m pip install -e './lerobot[core_scripts,training]' -e './Panthera-HT-V2_robot_lerobot[sdk,test]'
panthera-v2-check
panthera-v2-check --param-path robot_param/Leader.yaml
python -m pytest -q Panthera-HT-V2_robot_lerobot/tests
```

如使用其他目录布局，在检查前设置 `PANTHERA_V2_SDK_ROOT` 为 `Panthera-HT-V2_SDK` 的绝对路径。检查命令不连接硬件，输出解释器、NumPy、驱动版本、CAN 配置与关节顺序。缺少 SDK 时，依赖 SDK 的集成测试会跳过。

本项目在 Python 3.12、NumPy 2.2.6、Pinocchio 4.1.0 下通过离线验证。真实电机响应和控制参数仍需实机确认。

## 使用

参阅 [V2 适配说明](Panthera-HT-V2_robot_lerobot/README.md)，了解 `panthera_v2_follower`、`panthera_v2_leader` 的遥操作、拖动示教、采集、回放、双臂和相机配置。训练使用本仓库的 [LeRobot](lerobot/README.md) 和采集的数据集。
