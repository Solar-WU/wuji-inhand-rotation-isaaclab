# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

import torch

from isaaclab.assets import RigidObject
from isaaclab.managers import SceneEntityCfg
from isaaclab.sensors import ContactSensor


def _sensor_in_contact(env, sensor_name: str, threshold: float) -> torch.Tensor:
    """Check contact"""
    fm = env.scene[sensor_name].data.force_matrix_w       # (N,1,1,3)
    return torch.norm(fm, dim=-1).sum(dim=(-1, -2)) > threshold

def tip_slide_penalty(env, sensor_names: list[str], tip_body_names: list[str],
                      object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
                      robot_name: str = "robot", threshold: float = 1e-3) -> torch.Tensor:
    """Penalize relative slide velocity between tip and cub"""
    robot = env.scene[robot_name]
    obj: RigidObject = env.scene[object_cfg.name]
    obj_vel = obj.data.root_lin_vel_w   # (N,3)
    total = torch.zeros(env.num_envs, device=env.device)
    for sname, bname in zip(sensor_names, tip_body_names):
        bid = robot.find_bodies(bname)[0]
        tip_vel = robot.data.body_lin_vel_w[:, bid, :].squeeze(1)   # (N,3)
        rel = torch.norm(tip_vel - obj_vel, dim=-1)                 # (N,)
        in_contact = _sensor_in_contact(env, sname, threshold).float()
        total += rel * in_contact
    return total

def finger_self_collision_penalty(env, sensor_names: list[str],
                                  threshold: float = 1e-3) -> torch.Tensor:
    """Penalize self collision"""
    total = torch.zeros(env.num_envs, device=env.device)
    for name in sensor_names:
        s = env.scene[name]
        net = s.data.net_forces_w[:, 0, :]                      # (N,3)
        cube = s.data.force_matrix_w[:, 0, :, :].sum(dim=1)     # (N,3)
        non_cube = torch.norm(net - cube, dim=-1)               # (N,)
        total += (non_cube > threshold).float()                 # (N,)
    return total

def palm_detach_reward(env, palm_sensor_name: str, tip_sensor_names: list[str],
                       threshold: float = 1e-3) -> torch.Tensor:
    "Reward tip-only contact (no palm contact)"
    palm = _sensor_in_contact(env, palm_sensor_name, threshold)   # (N,)
    tip_any = torch.stack([_sensor_in_contact(env, n, threshold)
                           for n in tip_sensor_names], dim=-1).any(dim=-1)  # (N,)
    return ((~palm) & tip_any).float()

