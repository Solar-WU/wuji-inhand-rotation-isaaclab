# 舞肌灵巧手 手内旋转（Isaac Lab）

[English](README.md) | **中文**

在 [Isaac Lab](https://isaac-sim.github.io/IsaacLab/) 中实现 **舞肌灵巧手（Wuji Hand，20 自由度，右手）**
的手内方块重定向（in-hand cube reorientation）：PPO 策略（manager-based RL、GPU 批量 PhysX、`rsl_rl` 后端），
覆盖完整 SO(3) 目标空间。本项目是 [wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab)（官方 MuJoCo 实现）的
**非官方** Isaac Lab 对应版本，在 Isaac Lab 的手内操作框架上复现其任务与奖励设计。

## 任务

| 任务 ID | 说明 |
|---|---|
| `Wuji-Repose-Cube-v0` | 训练任务——默认 8192 环境，含完整域随机化。 |
| `Wuji-Repose-Cube-Play-v0` | 可视化 / 评估变体——少量环境，关闭随机化与超时。 |

## 环境要求

- Linux x86_64 + NVIDIA GPU（在 RTX 5090 上训练与测试）。
- 已安装 [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/) 与 [Isaac Lab](https://isaac-sim.github.io/IsaacLab/) —— 见 Isaac Lab [安装指南](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html)。
- 本任务使用 `replicate_physics=False`（per-env 接触传感器所必需），较吃系统内存——建议先用较小的 `--num_envs`，再观察内存逐步放大。

## 安装

在 `IsaacLab` 目录之外克隆本仓库，用装有 Isaac Lab 的 Python 解释器以可编辑模式安装扩展：

```bash
git clone https://github.com/Solar-WU/wuji-inhand-rotation-isaaclab.git
cd wuji-inhand-rotation-isaaclab

# 若 Isaac Lab 不在你的 conda/venv 解释器上，用 'PATH_TO_isaaclab.sh -p' 代替 'python'
python -m pip install -e source/wuji_inhand_rotation
```

## 生成手部 USD（首次运行前必做）

USD 文件不纳入版本控制（见 `.gitignore`）。首次运行前，从内置 URDF 生成非实例化手部 USD（奖励项的接触传感器所需）：

```bash
python scripts/convert_wuji_urdf.py \
  wuji_hand_description/urdf/right.urdf \
  wuji_hand_description/usd/right/wujihand_noninst.usd \
  --headless
```

生成的 USD 使用 `convex_decomposition` 碰撞、固定基座，并将指尖（`tip_link`）合并进 `link4`。

## 训练

```bash
# 先小规模冒烟测试
python scripts/rsl_rl/train.py --task Wuji-Repose-Cube-v0 --num_envs 256 --headless --max_iterations 200

# 正式训练（用你内存能承受的最大 --num_envs）
python scripts/rsl_rl/train.py --task Wuji-Repose-Cube-v0 --num_envs 4096 --headless
```

检查点与 TensorBoard 日志写入 `logs/rsl_rl/wuji_repose_cube/<时间戳>/`。

## 回放

```bash
python scripts/rsl_rl/play.py --task Wuji-Repose-Cube-Play-v0 --num_envs 16
```

### 检查用 agent

训练前用于验证场景与物理（手掌朝上、方块稳停掌心、传感器读数正常）：

```bash
python scripts/zero_agent.py   --task Wuji-Repose-Cube-Play-v0 --num_envs 1   # 零动作
python scripts/random_agent.py --task Wuji-Repose-Cube-Play-v0 --num_envs 1   # 随机动作
```

## 任务与奖励设计

本环境继承 Isaac Lab 的 manager-based 手内重定向任务，并把机器人替换为舞肌灵巧手。
目标为均匀采样的 SO(3) 朝向，仅在转到目标后才重新采样。

- **Command（命令）** — `InHandReOrientationCommand`；成功阈值 `0.2` rad（对齐 wuji-mjlab）。
- **Action（动作）** — `EMAJointPositionToLimitsAction`，作用于全部 20 个手指关节（EMA 平滑的位置目标）。
- **Observation（观测）** — 关节位置/速度、物体位姿与速度、目标位姿、目标四元数差、上一帧动作。
- **任务奖励** — `track_orientation_inv_l2`（稠密）与 `success_bonus`（达到目标 +250）。
- **正则项** — `hand_pose`（偏离静止姿态）、`joint_torque`、`action_rate`、`joint_vel`。
- **接触类奖励**（移植自 wuji-mjlab，基于逐 link 的 `ContactSensor`）：
  - `tip_slide` — 惩罚指尖在接触方块时的滑动。
  - `palm_detach` — 奖励仅指尖接触（方块不靠在手掌上）。
  - `finger_self_collision` — 惩罚手指自碰撞。

### 碰撞过滤

为复刻 MJCF 的 `contype/conaffinity` 分组，手掌 ↔ 近节（`link1`/`link2`）的物理碰撞**在代码中**过滤：
由一个 `@clone` 装饰的 spawn 函数对手部 prim 应用 `UsdPhysics.FilteredPairsAPI`，**不修改任何模型/USD 文件**。
这消除了静止姿态下的虚假穿模力，同时保留驱动自碰撞与操作奖励的指间/指尖接触。
可通过 `wuji_inhand_rotation_env_cfg.py` 中的 `ENABLE_PALM_COLLISION_FILTER` 开关切换。

## 仓库结构

```
scripts/
  convert_wuji_urdf.py            # URDF -> 非实例化 USD 转换脚本
  rsl_rl/{train,play,cli_args}.py # 训练 / 评估入口
  {zero,random}_agent.py, list_envs.py
source/wuji_inhand_rotation/wuji_inhand_rotation/
  assets/__init__.py              # WUJI_HAND_CFG（ArticulationCfg）
  tasks/manager_based/wuji_inhand_rotation/
    wuji_inhand_rotation_env_cfg.py  # 场景、MDP、碰撞过滤
    agents/rsl_rl_ppo_cfg.py         # PPO 超参数
    mdp/rewards.py                   # 接触类奖励项
wuji_hand_description/              # 舞肌灵巧手模型（meshes、urdf、mjcf 等）
```

## 引用与版权

- **舞肌灵巧手模型** — © [舞肌科技（Wuji Technology）](https://wuji.tech/)。`wuji_hand_description/`
  目录下的手部描述文件（meshes、URDF、MJCF 等）版权归舞肌科技所有，模型一切权利归其所有者；
  此处打包仅为使本项目自包含、便于复现。
- [wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab) — 官方 MuJoCo 实现，本项目在 Isaac Lab 中复现其任务与奖励设计。
- [Isaac Lab](https://github.com/isaac-sim/IsaacLab) — 本项目所基于的仿真与强化学习框架。

## 许可证

本仓库**代码**以 BSD-3-Clause 许可证发布（见 [LICENSE](LICENSE)），仅适用于项目代码；
`wuji_hand_description/` 下的舞肌灵巧手模型文件受其所有者条款约束——见上方「引用与版权」。
