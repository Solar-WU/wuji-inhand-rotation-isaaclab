# Copyright (c) 2022-2025, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg

from isaaclab.utils import configclass
from isaaclab.sensors import ContactSensorCfg

import isaaclab.envs.mdp as base_mdp
from . import mdp as custom_mdp

import isaaclab_tasks.manager_based.manipulation.inhand.inhand_env_cfg as inhand_env_cfg

# --- for physics collision filtering (palm <-> proximal links) ---
from pxr import UsdPhysics
from isaaclab.sim.utils import clone
from isaaclab.sim.spawners.from_files.from_files import _spawn_from_usd_file

##
# Pre-defined configs
##

from wuji_inhand_rotation.assets import WUJI_HAND_CFG
TIP_LINKS = [f"right_finger{i}_link4" for i in range(1, 6)]
TIP_SENSORS = [f"{l}_contact" for l in TIP_LINKS]
SELF_LINKS = [f"right_finger{i}_link{j}" for i in range(1, 6) for j in (1, 2, 3)]
ALL_FINGER_SENSORS = (
    [f"right_finger{i}_link{j}_contact" for i in range(1, 6) for j in (1, 2, 3)]
    + TIP_SENSORS  # link4
)

##
# Physics collision filter (palm <-> proximal links)
##
# Eliminates the rest-pose penetration between right_palm_link and the proximal 
# finger links (link1/link2). This mirrors the MJCF contype/conaffinity
# grouping (link1 = no collision, link2 = group 2 != palm's group 1),  — the 
# filter is authored on the in-memory stage at spawn time and propagated to 
# all envs by the @clone decorator.
#
# Set ENABLE_PALM_COLLISION_FILTER = False to enable all-pairs self-collision).
ENABLE_PALM_COLLISION_FILTER = True


@clone
def spawn_wuji_with_palm_filter(prim_path, cfg, translation=None, orientation=None, **kwargs):
    """Spawn the hand USD, then disable palm<->link1/link2 collision on the source prim.

    @clone calls this once on the source (env_0) prim and clones the result (with the
    filter relationship) to all environments, remapping the targets per env.
    """
    prim = _spawn_from_usd_file(prim_path, cfg.usd_path, cfg, translation, orientation)
    stage = prim.GetStage()
    palm = stage.GetPrimAtPath(f"{prim_path}/right_palm_link")
    rel = UsdPhysics.FilteredPairsAPI.Apply(palm).CreateFilteredPairsRel()
    for i in range(1, 6):
        for j in (1, 2):
            rel.AddTarget(f"{prim_path}/right_finger{i}_link{j}")
    return prim


##
# Scene definition
##

@configclass
class WujiInhandRotationEnvCfg(inhand_env_cfg.InHandObjectEnvCfg):
    """In-hand cube reorientation with Wuji Hand."""

    def __post_init__(self):
        super().__post_init__()
        self.rewards.hand_pose = RewTerm(func=base_mdp.joint_deviation_l1,
                                         weight=-0.05,
                                         params={"asset_cfg": SceneEntityCfg("robot")},)
        self.rewards.joint_torque = RewTerm(func=base_mdp.joint_torques_l2,
                                            weight=-1.0e-3,)
        self.rewards.tip_slide = RewTerm(func=custom_mdp.tip_slide_penalty,
                                         weight=-0.05,
                                         params={"sensor_names": TIP_SENSORS, "tip_body_names": TIP_LINKS},)
        self.rewards.palm_detach = RewTerm(func=custom_mdp.palm_detach_reward,
                                           weight=0.5,
                                           params={"palm_sensor_name": "palm_contacts", "tip_sensor_names": TIP_SENSORS},)
        self.rewards.finger_self_collision = RewTerm(func=custom_mdp.finger_self_collision_penalty,
                                                     weight=-0.5,
                                                     params={"sensor_names": ALL_FINGER_SENSORS},)

        # Robot
        self.scene.robot = WUJI_HAND_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.clone_in_fabric = False
        self.scene.replicate_physics = False
        # disable palm <-> proximal-link physics collision
        if ENABLE_PALM_COLLISION_FILTER:
            self.scene.robot.spawn.func = spawn_wuji_with_palm_filter

        # Object
        self.scene.object.init_state.pos=(0.0, 0.0, 0.55)
        # scale the cube to fit the size of Wuji Hand
        self.scene.object.spawn.scale = (0.8, 0.8, 0.8)
        self.scene.object.spawn.activate_contact_sensors = True

        # Sensors
        # Fingertip
        for link in TIP_LINKS:
            setattr(self.scene, f"{link}_contact",
                ContactSensorCfg(prim_path="{ENV_REGEX_NS}/Robot/" + link,
                                 filter_prim_paths_expr=["{ENV_REGEX_NS}/object"],
                                 track_pose=False,),)
        
        # Finger links
        for body in SELF_LINKS:
            setattr(self.scene, f"{body}_contact",
                ContactSensorCfg(
                    prim_path="{ENV_REGEX_NS}/Robot/" + body,
                    filter_prim_paths_expr=["{ENV_REGEX_NS}/object"],
                    track_pose=False,
                ),
            )
        
        # Palm
        self.scene.palm_contacts = ContactSensorCfg(
            prim_path="{ENV_REGEX_NS}/Robot/right_palm_link",
            filter_prim_paths_expr=["{ENV_REGEX_NS}/object"],
            track_pose=False,)

        # Position offset
        self.scene.num_envs = self.scene.num_envs
        # self.commands.object_pose.init_pos_offset = (0.0, 0.0, -0.04)
        # self.commands.object_pose.marker_pos_offset = (-0.2, -0.06, 0.08)

        # Drop threshold
        self.terminations.object_out_of_reach.params["threshold"] = 0.3

@configclass
class WujiInhandRotationEnvCfg_PLAY(WujiInhandRotationEnvCfg):
    """Smaller, no-randomization variant for visualization / evaluation."""

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 50
        self.observations.policy.enable_corruption = False
        self.terminations.time_out = None           
