# WujiHand In-Hand Reorientation (Isaac Lab)

**English** | [中文](README_zh.md)

In-hand cube reorientation on the **Wuji Hand** (20-DoF, right hand) in
[Isaac Lab](https://isaac-sim.github.io/IsaacLab/): PPO policies (manager-based RL, GPU-batched PhysX,
`rsl_rl` backend) covering the full SO(3) goal space. A non-official Isaac Lab counterpart to
[wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab), reproducing its task and reward design on
Isaac Lab's in-hand manipulation framework.

## Tasks

| Task ID | Description |
|---|---|
| `Wuji-Repose-Cube-v0` | Training task — 8192 envs by default, full domain randomization. |
| `Wuji-Repose-Cube-Play-v0` | Visualization / eval variant — few envs, randomization and time-out disabled. |

## Requirements

- Linux x86_64 with an NVIDIA GPU (trained and tested on an RTX 5090).
- [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/) and [Isaac Lab](https://isaac-sim.github.io/IsaacLab/) — see the Isaac Lab [installation guide](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html).
- The task uses `replicate_physics=False` (required for per-environment contact sensors), which is RAM-heavy — start with a small `--num_envs` and scale up while watching system memory.

## Installation

Clone this repository outside the `IsaacLab` directory, then install the extension in editable mode with a
Python interpreter that has Isaac Lab available:

```bash
git clone https://github.com/Solar-WU/wuji-inhand-rotation-isaaclab.git
cd wuji-inhand-rotation-isaaclab

# use 'PATH_TO_isaaclab.sh -p' instead of 'python' if Isaac Lab is not on your conda/venv interpreter
python -m pip install -e source/wuji_inhand_rotation
```

## Generate the hand USD (required before first run)

USD files are not tracked (see `.gitignore`). Generate the non-instanceable hand USD from the bundled
URDF once — it is required for the contact sensors used by the reward terms:

```bash
python scripts/convert_wuji_urdf.py \
  wuji_hand_description/urdf/right.urdf \
  wuji_hand_description/usd/right/wujihand_noninst.usd \
  --headless
```

The output uses `convex_decomposition` collision, a fixed base, and merges the fingertip (`tip_link`) into `link4`.

## Train

```bash
# smoke test first (small scale)
python scripts/rsl_rl/train.py --task Wuji-Repose-Cube-v0 --num_envs 256 --headless --max_iterations 200

# full run (use the largest --num_envs your RAM allows)
python scripts/rsl_rl/train.py --task Wuji-Repose-Cube-v0 --num_envs 4096 --headless
```

Checkpoints and TensorBoard logs are written to `logs/rsl_rl/wuji_repose_cube/<timestamp>/`.

## Play

```bash
python scripts/rsl_rl/play.py --task Wuji-Repose-Cube-Play-v0 --num_envs 16
```

### Sanity-check agents

Verify the scene and physics before training (palm-up pose, cube resting in hand, sensors reading):

```bash
python scripts/zero_agent.py   --task Wuji-Repose-Cube-Play-v0 --num_envs 1   # zero action
python scripts/random_agent.py --task Wuji-Repose-Cube-Play-v0 --num_envs 1   # random action
```

## Task & reward design

The environment subclasses Isaac Lab's manager-based in-hand reorientation task and swaps in the Wuji Hand.
The goal is a uniformly sampled SO(3) orientation, resampled only once reached.

- **Command** — `InHandReOrientationCommand`; orientation success threshold `0.2` rad (matches wuji-mjlab).
- **Action** — `EMAJointPositionToLimitsAction` over all 20 finger joints (EMA-smoothed position targets).
- **Observations** — joint pos/vel, object pose and velocity, goal pose, goal-quat difference, last action.
- **Task rewards** — `track_orientation_inv_l2` (dense) and `success_bonus` (+250 on reaching the goal).
- **Regularizers** — `hand_pose` (deviation from rest), `joint_torque`, `action_rate`, `joint_vel`.
- **Contact-based rewards** (ported from wuji-mjlab, via per-link `ContactSensor`s):
  - `tip_slide` — penalize fingertip sliding while in contact with the cube.
  - `palm_detach` — reward fingertip-only contact (cube not resting on the palm).
  - `finger_self_collision` — penalize finger self-collision.

### Collision filtering

To mirror the MJCF `contype/conaffinity` grouping, the palm ↔ proximal-link (`link1`/`link2`) physics
collisions are filtered **in code**: a `@clone`-decorated spawn function applies `UsdPhysics.FilteredPairsAPI`
to the hand prim, so no model or USD file is edited. This removes a spurious rest-pose penetration force while
keeping the finger-finger and fingertip contacts that drive the self-collision and manipulation rewards.
Toggle with `ENABLE_PALM_COLLISION_FILTER` in `wuji_inhand_rotation_env_cfg.py`.

## Repository layout

```
scripts/
  convert_wuji_urdf.py            # URDF -> non-instanceable USD converter
  rsl_rl/{train,play,cli_args}.py # training / evaluation entry points
  {zero,random}_agent.py, list_envs.py
source/wuji_inhand_rotation/wuji_inhand_rotation/
  assets/__init__.py              # WUJI_HAND_CFG (ArticulationCfg)
  tasks/manager_based/wuji_inhand_rotation/
    wuji_inhand_rotation_env_cfg.py  # scene, MDP, collision filter
    agents/rsl_rl_ppo_cfg.py         # PPO hyperparameters
    mdp/rewards.py                   # contact-based reward terms
wuji_hand_description/              # Wuji Hand model (meshes, urdf, mjcf, ...)
```

## Reference

- **Wuji Hand model** — © [Wuji Technology (舞肌)](https://wuji.tech/). The hand description files under
  `wuji_hand_description/` (meshes, URDF, MJCF, etc.) are the property of Wuji Technology; all rights to the
  hand model remain with their owner. They are bundled here only to keep this project self-contained.
- [wuji-mjlab](https://github.com/wuji-technology/wuji-mjlab) — the official MuJoCo implementation whose task
  and reward design this project reproduces in Isaac Lab.
- [Isaac Lab](https://github.com/isaac-sim/IsaacLab) — the simulation and RL framework this project builds on.

## License

The code in this repository is released under the BSD-3-Clause License (see [LICENSE](LICENSE)). This applies
to the project code only; the Wuji Hand model files under `wuji_hand_description/` are subject to their
owner's terms — see [Reference](#reference).
