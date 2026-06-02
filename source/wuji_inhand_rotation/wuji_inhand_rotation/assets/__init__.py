"""Articulation configuration for the Wuji Hand (right, 20-DoF)."""

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

_REPO_ROOT = Path(__file__).resolve().parents[4]
WUJIHAND_USD_PATH = str(
    _REPO_ROOT / "wuji_hand_description" / "usd" / "right" / "wujihand_noninst.usd"
)

WUJI_HAND_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=WUJIHAND_USD_PATH,
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=True,
            retain_accelerations=False,
            enable_gyroscopic_forces=False,
            angular_damping=0.01,
            max_linear_velocity=1000.0,
            max_angular_velocity=3666.93,
            max_depenetration_velocity=1000.0,
            max_contact_impulse=1e32,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=0,
            sleep_threshold=0.005,
            stabilization_threshold=0.0005,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.11, 0.0, 0.35),
        rot=(0.70711, 0.0, -0.70711, 0.0),
        joint_pos={
        "right_finger.*_joint1": 0.3,
        "right_finger.*_joint2": 0.0,
        "right_finger.*_joint3": 0.3,
        "right_finger.*_joint4": 0.3,
        },
    ),
    actuators={
        "fingers": ImplicitActuatorCfg(
            joint_names_expr=["right_finger.*_joint.*"],
            effort_limit_sim=0.5,
            velocity_limit_sim=100.0,
            stiffness=1.0,
            damping=0.1,
            armature=0.005,
            friction=0.01,
        ),
    },
    soft_joint_pos_limit_factor=1.0
)
